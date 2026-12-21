"""Выбор звука по триггеру, приведение формата к ReSpeaker, анимации и загрузка пака в ``SoundNode``.

Перенесено из ``test/test_sound_node.py``. Тот файл CI не собирал (``collect_ignore_glob`` в ``test/conftest.py``), и
четыре его проверки сгнили: ждали группу ``angry``, индекс устройства ``0`` и пустой словарь звуков там, где с #5152
лежат клипы Химеры. Здесь — только то, чего нет у соседей: события и очередь звука проверяет ``test_sound_events.py``,
голос оператора — ``test_sound_voice_passthrough.py``, счёт mp3 — ``test_sound_pack_count.py``.
"""

from __future__ import annotations

import json
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

import rob_box_voice.sound_node as sn_module
from rob_box_voice.sound_node import SoundNode


def _segment(frame_rate=16000, channels=1, samples=(0, 16384, -32768)):
    """Звук-заглушка: частота, каналы и отсчёты int16, как у ``pydub.AudioSegment``."""
    seg = types.SimpleNamespace(frame_rate=frame_rate, channels=channels, get_array_of_samples=lambda: list(samples))
    seg.set_frame_rate = MagicMock(side_effect=lambda rate: _segment(rate, channels, samples))
    return seg


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(sn_module, "sd", MagicMock())
    node = SoundNode()
    node.sounds = {}
    node.trigger_map = {}
    node.playback_manager = MagicMock()
    node.playback_manager.play_audio.return_value = True
    node.cleanup_playback_noise = lambda: None
    node.trigger_animations = False
    return node


# ── выбор звука: каталог → имя файла → группа → похожее имя ──────────────────────────────────────


def test_trigger_of_the_catalog_wins_over_a_file_with_the_same_name(node):
    node.sounds = {"error": _segment(), "glitch_error": _segment()}
    node.trigger_map = {"error": "glitch_error"}
    assert node.select_sound("error") == "glitch_error"


def test_catalog_entry_without_a_loaded_file_falls_back_to_the_file_name(node):
    node.sounds = {"error": _segment()}
    node.trigger_map = {"error": "нет_такого_файла"}
    assert node.select_sound("error") == "error"


def test_direct_file_name_is_a_trigger(node):
    node.sounds = {"school_bell": _segment()}
    assert node.select_sound("school_bell") == "school_bell"


def test_group_picks_only_among_loaded_sounds(node, monkeypatch):
    offered = []

    def pick(names):
        offered.append(list(names))
        return names[-1]

    monkeypatch.setattr(sn_module.random, "choice", pick)
    group = node.sound_groups["talk"]
    assert len(group) >= 3
    node.sounds = {group[0]: _segment(), group[2]: _segment()}  # второго звука группы в паке нет
    assert node.select_sound("talk") == group[2]
    assert offered == [[group[0], group[2]]]


def test_group_without_loaded_sounds_falls_back_to_a_similar_name(node):
    node.sounds = {"small_talk_fx": _segment()}
    assert node.select_sound("talk") == "small_talk_fx"


def test_similar_name_is_found_without_regard_to_case(node):
    node.sounds = {"angry_scream": _segment(), "happy_laugh": _segment()}
    assert node.select_sound("ANGRY") == "angry_scream"


def test_unknown_trigger_is_not_invented(node):
    node.sounds = {"happy_laugh": _segment()}
    assert node.select_sound("nonexistent_sound") is None


# ── формат для ReSpeaker: 16 кГц, два канала, float32 ────────────────────────────────────────────


def _played(node):
    assert node.playback_manager.play_audio.call_count == 1
    return node.playback_manager.play_audio.call_args.kwargs


def test_mono_sound_is_played_as_two_equal_channels_normalised_to_float(node):
    node.sounds = {"beep": _segment(channels=1, samples=(0, 16384, -32768))}
    node.play_sound_thread("beep", "beep")
    played = _played(node)
    assert played["sample_rate"] == 16000 and played["blocking"] is True and played["node_name"] == "sound_node"
    assert played["audio_data"].dtype == np.float32
    assert played["audio_data"].tolist() == [[0.0, 0.0], [0.5, 0.5], [-1.0, -1.0]]


def test_stereo_sound_keeps_its_two_channels(node):
    node.sounds = {"wide": _segment(channels=2, samples=(0, 16384, -32768, 16384))}
    node.play_sound_thread("wide", "wide")
    assert _played(node)["audio_data"].tolist() == [[0.0, 0.5], [-1.0, 0.5]]


def test_sound_of_another_rate_is_resampled_to_16_khz(node):
    source = _segment(frame_rate=44100)
    node.sounds = {"hi_fi": source}
    node.play_sound_thread("hi_fi", "hi_fi")
    source.set_frame_rate.assert_called_once_with(16000)
    assert _played(node)["sample_rate"] == 16000


def test_sound_already_at_16_khz_is_not_resampled(node):
    source = _segment(frame_rate=16000)
    node.sounds = {"native": source}
    node.play_sound_thread("native", "native")
    source.set_frame_rate.assert_not_called()


# ── анимации лица к звуку ────────────────────────────────────────────────────────────────────────


@pytest.fixture
def animated(node):
    node.trigger_animations = True
    node.animation_pub = MagicMock()
    return node


def _animations(node):
    return [call.args[0].data for call in node.animation_pub.publish.call_args_list]


def test_playing_a_sound_sends_its_animation_once(animated):
    animated.sounds = {"thinking": _segment()}
    animated.play_sound_thread("thinking", "thinking")
    assert _animations(animated) == ["thinking"]


def test_no_animation_is_sent_when_animations_are_off(animated):
    animated.trigger_animations = False
    animated.sounds = {"thinking": _segment()}
    animated.play_sound_thread("thinking", "thinking")
    assert _animations(animated) == []


@pytest.mark.parametrize("trigger, animation", [
    ("thinking", "thinking"),
    ("angry_1", "angry"),
    ("cute", "happy"),
    ("very_cute", "very_happy"),
    ("talk", "talking"),
    ("robot_sigh", "sad"),
    ("нет_в_таблице", "нет_в_таблице"),
])
def test_trigger_maps_to_its_animation(animated, trigger, animation):
    animated.trigger_animation(trigger)
    assert _animations(animated) == [animation]


@pytest.mark.parametrize("trigger", ["ui_confirm", "robot_drip_a1", "robot_affirm"])
def test_sounds_marked_as_having_no_animation_send_nothing(animated, trigger):
    animated.trigger_animation(trigger)
    assert _animations(animated) == []


def test_failed_animation_publish_does_not_break_the_sound(animated):
    animated.animation_pub.publish.side_effect = RuntimeError("издатель закрыт")
    animated.sounds = {"thinking": _segment()}
    animated.play_sound_thread("thinking", "thinking")
    assert animated.playback_manager.play_audio.call_count == 1


# ── тишина после звука (белый шум ReSpeaker) ─────────────────────────────────────────────────────


def test_cleanup_stops_the_device_and_waits_for_the_usb_path(node, monkeypatch):
    sleeps = []
    monkeypatch.setattr(sn_module.time, "sleep", sleeps.append)
    SoundNode.cleanup_playback_noise(node)
    sn_module.sd.stop.assert_called_once_with()
    assert sleeps == [0.1]


def test_cleanup_survives_a_device_error(node, monkeypatch):
    monkeypatch.setattr(sn_module.time, "sleep", lambda _seconds: None)
    sn_module.sd.stop.side_effect = RuntimeError("устройство занято")
    SoundNode.cleanup_playback_noise(node)


# ── громкость на лету и загрузка пака ────────────────────────────────────────────────────────────


def test_volume_change_reloads_the_pack_with_the_new_volume(node):
    node.load_sounds = MagicMock()
    result = node.parameters_callback([types.SimpleNamespace(name="volume_db", value=-6.0)])
    assert node.volume_db == -6.0
    node.load_sounds.assert_called_once_with()
    assert result.successful is True


def test_other_parameter_does_not_reload_the_pack(node):
    before = node.volume_db
    node.load_sounds = MagicMock()
    result = node.parameters_callback([types.SimpleNamespace(name="trigger_animations", value=False)])
    assert node.volume_db == before
    node.load_sounds.assert_not_called()
    assert result.successful is True


class _Mp3Reader:
    @staticmethod
    def from_mp3(_path):
        return _segment()


@pytest.fixture
def quiet_loaders(monkeypatch):
    """Клипы Химеры и клипы-ответы — свои тесты; здесь только пак эффектов."""
    monkeypatch.setattr(sn_module, "AudioSegment", _Mp3Reader)
    monkeypatch.setattr(sn_module, "load_chimera_clips", lambda _node, _directory: 0)
    monkeypatch.setattr(sn_module, "load_answer_clips", lambda _node: 0)


def test_missing_pack_directory_is_reported_as_a_state_and_loads_nothing(node, tmp_path, quiet_loaders):
    node.sound_pack_dir = str(tmp_path / "нет_каталога")
    node.publish_state = MagicMock()
    node.load_sounds()
    node.publish_state.assert_called_once_with("error_no_dir")
    assert node.sounds == {}


def test_catalog_triggers_point_at_mp3_names_and_the_pack_is_loaded(node, tmp_path, quiet_loaders):
    catalog = {"sounds": {
        "glitch_error.mp3": {"trigger": "robot_glitch"},
        "notes.txt": {"trigger": "не_звук"},
        "school_bell.mp3": {},
    }}
    (tmp_path / "sound_catalog.json").write_text(json.dumps(catalog), encoding="utf-8")
    for name in ("glitch_error.mp3", "school_bell.mp3", "README.md"):
        (tmp_path / name).write_bytes(b"")
    node.sound_pack_dir = str(tmp_path)
    node.volume_db = 0
    node.load_sounds()
    assert node.trigger_map == {"robot_glitch": "glitch_error"}
    assert set(node.sounds) == {"glitch_error", "school_bell"}
    assert node.select_sound("robot_glitch") == "glitch_error"
