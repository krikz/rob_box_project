"""Зверь в сказке подаёт голос (ADR-0175 §1.1): вместо синтеза реплики «(трубит слон)» звучит запись из поставки.

Где кричать, решает ядро (``rob_box_dialog.plan.cries``, там и тесты), сказку целиком ведёт хост выступления
(``test_perform_host.py``); здесь - какой звук встаёт в реплику.
"""

from __future__ import annotations

import hashlib
import json
import types
import wave
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

from rob_box_dialog.plan.cries import BEASTS
from rob_box_mcp_tools.chimera_package import RATE_HZ, creatures, read_cries
from test.unit.tts.test_provider_chain import _playback_node

from rob_box_voice.core import cries, phrase_store
from rob_box_voice.core.speech_timing import Presynth
from rob_box_voice.tts_node import TTSNode

LOUD = 0.5


class _AtOnce:
    """Пул, что исполняет сразу."""

    def submit(self, work, *args):
        work(*args)


def _package(folder: Path, *rows) -> Path:
    """Поставка из криков ``(зверь, крик, начала слов)``: у каждого своя длина, громкость - :data:`LOUD`."""
    calls = []
    for number, (creature, name, *words) in enumerate(rows, 1):
        path = folder / f"cry_{number}.wav"
        with wave.open(str(path), "wb") as record:
            record.setnchannels(1)
            record.setsampwidth(2)
            record.setframerate(RATE_HZ)
            record.writeframes(np.full(number * 1000, int(LOUD * 32768), dtype="<i2").tobytes())
        calls.append({"creature": creature, "call": name, "words": words, "file": path.name,
                      "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    (folder / "profile.json").write_text(json.dumps({"calls": calls}, ensure_ascii=False), encoding="utf-8")
    return folder


@pytest.fixture
def package(tmp_path, monkeypatch):
    monkeypatch.setenv("CHIMERA_PACKAGE_DIR", str(tmp_path))
    return lambda *rows: _package(tmp_path, *rows)


@pytest.fixture
def node():
    lines = []
    log = types.SimpleNamespace(info=lines.append, warning=lines.append)
    return types.SimpleNamespace(get_logger=lambda: log, lines=lines)


def _taken(node, voice="крик:тюлень", caption="(лает тюлень)"):
    ctx = {"audio_np": None, "sample_rate": 48000, "used_provider": None, "used_voice": None, "result": {}}
    assert cries.take(node, voice, caption, ctx) is True
    return ctx


def test_the_caption_picks_the_cry_and_it_is_as_loud_as_the_voice(package, node):
    package(("тюлень", "вой", "воет"), ("тюлень", "лай", "лает"))
    ctx = _taken(node)
    assert len(ctx["audio_np"]) == 2000 and ctx["sample_rate"] == RATE_HZ and ctx["audio_np"].dtype == np.float32
    assert ctx["audio_np"].max() == pytest.approx(LOUD * cries.LEVEL, abs=1e-3)


def test_the_cry_has_no_provider_and_its_voice_is_not_a_replacement(package, node):
    """Голос робота остаётся прежним: ``provider_state`` без провайдера не публикуется, ``voice_changed`` - тоже."""
    package(("тюлень", "лай", "лает"))
    ctx = _taken(node)
    assert ctx["used_provider"] == "" and ctx["used_voice"] == "крик:тюлень"


def test_the_same_cry_does_not_sound_twice_in_a_row(package, node):
    package(("тюлень", "вой"), ("тюлень", "лай"))
    lengths = [len(_taken(node, caption="(кричит тюлень)")["audio_np"]) for _ in range(6)]
    assert all(now != before for before, now in zip(lengths, lengths[1:]))


def test_a_missing_cry_is_a_moment_of_silence_and_not_a_caption_read_aloud(package, node):
    package(("тюлень", "лай"))
    ctx = _taken(node, voice="крик:слон", caption="(трубит слон)")
    assert not ctx["audio_np"].any() and 0 < len(ctx["audio_np"]) < RATE_HZ
    assert "слон" in node.lines[-1]


@pytest.mark.parametrize("voice", [None, "", "male-qn-qingse", "chimera_child"])
def test_ordinary_speech_goes_to_synthesis(package, node, voice):
    package(("тюлень", "лай"))
    ctx = {}
    assert cries.take(node, voice, "Тюлень лает.", ctx) is False and ctx == {}


def test_the_cry_is_ready_whoever_speaks_now(package, node):
    """Готовые реплики спрашивают первыми, и крик - раньше всех условий хранилища: провайдер и длина ему не важны."""
    package(("тюлень", "лай"))
    ctx = {}
    assert phrase_store.take(node, ["yandex", "silero"], "крик:тюлень", None, "(лает тюлень)", "speaker", ctx)
    assert len(ctx["audio_np"]) == 1000


def test_the_node_plays_the_cry_without_the_cloud_and_keeps_its_own_voice(package):
    """Весь путь реплики: пред-синтез берёт запись, звучание - её же, как всякую речь робота."""
    package(("слон", "труба", "труб"))
    robot = _playback_node()
    robot._publish_provider_state, robot._publish_tts_finished = MagicMock(), MagicMock()
    request = {"speech_id": "cry", "voice": "крик:слон", "text": "(трубит слон)"}
    presynth, ready = Presynth(executor=_AtOnce()), []
    robot._sap_run_provider_chain = TTSNode._sap_run_provider_chain.__get__(robot, type(robot))
    presynth.run(robot, request, lambda _sid, seconds, _ctx: ready.append(seconds), lambda _sid: False)
    assert ready == [pytest.approx(1000 / RATE_HZ)]

    TTSNode._synthesize_and_play(robot, request["text"], None, "cry", voice=request["voice"],
                                 prebaked_audio=presynth.claim("cry"))
    played = robot.playback_manager.play_audio.call_args.kwargs
    assert len(played["audio_data"]) == 1000 and played["sample_rate"] == RATE_HZ
    robot._synthesize_minimax.assert_not_called()
    robot._publish_audio.assert_called_once()  # эхоподавлению и записи крик слышен, как речь
    robot._publish_provider_state.assert_not_called()
    assert robot._publish_tts_finished.call_args.kwargs["success"] is True


def test_every_cry_of_the_robot_has_its_beast_in_the_tales():
    """Поставка из репозитория: у каждого зверя, который умеет кричать, есть слова, которыми его зовёт сказка."""
    delivery = str(Path(__file__).resolve().parents[5] / "sound_pack" / "chimera")
    assert set(creatures(delivery)) <= {beast.sound for beast in BEASTS} and read_cries(delivery)
