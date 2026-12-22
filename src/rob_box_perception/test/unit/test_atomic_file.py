"""Запись файла целиком или никак."""

from __future__ import annotations

import os

import pytest

from rob_box_perception.utils.atomic_file import write_atomically


def test_new_file_replaces_the_old_one(tmp_path):
    path = tmp_path / "new" / "layer.json"
    write_atomically(path, b"long old text")
    write_atomically(path, b"new")
    assert path.read_bytes() == b"new"
    assert [one.name for one in path.parent.iterdir()] == ["layer.json"]


def test_interrupted_write_keeps_the_old_file(tmp_path, monkeypatch):
    path = tmp_path / "layer.json"
    write_atomically(path, b"old")

    def no_space(_descriptor):
        raise OSError("No space left on device")

    monkeypatch.setattr(os, "fsync", no_space)
    with pytest.raises(OSError):
        write_atomically(path, b"new")
    assert path.read_bytes() == b"old"
