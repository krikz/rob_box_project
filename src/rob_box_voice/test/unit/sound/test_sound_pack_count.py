"""Итог загрузки пака звуков считает mp3, а не все файлы каталога.

21.12.2026 на роботе ``sound_node`` писал «Загружено звуков: 54/62» — восемь «потерянных» были README, каталог
звуков, скрипты подготовки пака и каталог ``chimera``. Потерянных звуков не было, строка врала.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from rob_box_voice import sound_node


class _Clip:
    frame_rate = 24000

    def __init__(self, louder: int = 0):
        self.louder = louder

    def __len__(self):
        return 500

    def __add__(self, volume_db):
        return _Clip(self.louder + volume_db)


class _Mp3Reader:
    """Вместо pydub: «битый» файл — тот, в чьём имени есть ``broken``."""

    @staticmethod
    def from_mp3(path):
        if "broken" in Path(path).name:
            raise ValueError("не mp3")
        return _Clip()


class _Node:
    def __init__(self, volume_db: int = 0):
        self.sounds = {}
        self.volume_db = volume_db
        self.infos = []
        self.errors = []

    def get_logger(self):
        return self

    def info(self, line, *_a, **_k):
        self.infos.append(line)

    def error(self, line, *_a, **_k):
        self.errors.append(line)


@pytest.fixture()
def pack(tmp_path, monkeypatch):
    monkeypatch.setattr(sound_node, "AudioSegment", _Mp3Reader)
    for name in ("talk_1.mp3", "talk_2.mp3", "README.md", "sound_catalog.json", "measure_durations.py"):
        (tmp_path / name).write_bytes(b"")
    (tmp_path / "chimera").mkdir()
    return tmp_path


def test_only_mp3_files_are_counted(pack):
    node = _Node()
    assert sound_node.load_effect_sounds(node, str(pack)) == (2, 2)
    assert set(node.sounds) == {"talk_1", "talk_2"}
    assert node.errors == []


def test_broken_mp3_stays_visible_in_the_count_and_in_the_log(pack):
    (pack / "broken.mp3").write_bytes(b"")
    node = _Node()
    assert sound_node.load_effect_sounds(node, str(pack)) == (2, 3)
    assert "broken" not in node.sounds
    assert len(node.errors) == 1 and "broken.mp3" in node.errors[0]


def test_volume_is_applied_to_every_loaded_sound(pack):
    node = _Node(volume_db=-3)
    sound_node.load_effect_sounds(node, str(pack))
    assert {clip.louder for clip in node.sounds.values()} == {-3}


def test_empty_pack_is_zero_of_zero(tmp_path, monkeypatch):
    monkeypatch.setattr(sound_node, "AudioSegment", _Mp3Reader)
    (tmp_path / "README.md").write_bytes(b"")
    assert sound_node.load_effect_sounds(_Node(), str(tmp_path)) == (0, 0)
