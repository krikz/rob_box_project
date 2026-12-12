"""Нода звука берёт клипы Химеры из того же каталога, что профиль поставки (#5152).

``package_dir()`` — единственный путь. ``sound_pack_dir/chimera`` и ``/opt/rob_box/chimera`` сюда не входят:
два каталога снова разошлись бы (ADR-0148). Битый хеш и чужой wav в словарь не кладутся.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path

from rob_box_mcp_tools.chimera_package import package_dir, verified_clip
from rob_box_voice.sound_node import load_chimera_clips

BIRD = "bird_chirps_16k_notail.wav"
SEAL = "seal_zap_16k_notail.wav"


def _repo_clips() -> Path:
    """Каталог поставки. CI копирует тест в test_ws/src и sound_pack рядом с ним.

    Считать parents[N] нельзя: в чекауте и в test_ws число уровней разное. Идём вверх
    до корня, где лежит sound_pack/chimera/profile.json.
    """
    here = Path(__file__).resolve()
    for ancestor in Path(__file__).resolve().parents:
        profile = ancestor / "sound_pack" / "chimera" / "profile.json"
        if profile.is_file():
            return profile.parent
    raise FileNotFoundError(f"sound_pack/chimera/profile.json не найден от {here}")


REPO_CLIPS = _repo_clips()
#: Файлы, которые объявляет профиль поставки. Число клипов берётся отсюда, а не цифрой в тесте:
#: поставка растёт (битбокс, #5492), а правило одно — грузится всё сверенное и ничего сверх.
DECLARED = [row["file"] for row in json.loads((REPO_CLIPS / "profile.json").read_text(encoding="utf-8"))["calls"]]


class _ClipNode:
    def __init__(self):
        self.sounds = {}
        self.volume_db = 0
        self.lines = []

    def get_logger(self):
        return self

    def info(self, line, *_a, **_k):
        self.lines.append(line)

    def error(self, line, *_a, **_k):
        self.lines.append(line)


def test_sound_node_loads_only_verified_clips_from_package_dir(tmp_path, monkeypatch):
    root = tmp_path / "chimera"
    shutil.copytree(REPO_CLIPS, root)
    seal = root / SEAL
    seal.write_bytes(seal.read_bytes()[:-1] + b"\x00")
    (root / "чужой.wav").write_bytes(b"RIFF")
    monkeypatch.setenv("CHIMERA_PACKAGE_DIR", str(root))

    node = _ClipNode()
    loaded = load_chimera_clips(node, package_dir())

    assert package_dir() == str(root)
    assert SEAL in DECLARED and len(DECLARED) == len(set(DECLARED))
    assert loaded == len(DECLARED) - 1  # всё объявленное, кроме клипа с испорченным байтом
    assert set(node.sounds) == set(DECLARED) - {SEAL}
    assert BIRD in node.sounds and SEAL not in node.sounds and "чужой.wav" not in node.sounds
    assert verified_clip(str(root), BIRD) is True
    assert verified_clip(str(root), SEAL) is False
    assert any(BIRD in line for line in node.lines)
