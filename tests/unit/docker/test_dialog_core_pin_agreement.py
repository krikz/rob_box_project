"""Пины ядра в образах — один тег (#4932).

Источник истины — docker/sound/voice_assistant/Dockerfile. telegram_bot
сверяется с ним. Расхождение или пропавший пин роняют тест. Сети нет:
читаются только Dockerfile. Логика сверки — та же функция, что у CI-гарда.

Шаг 2 #4932: образы уходят с копии src/ на пакет ядра по одному. Каждый
Dockerfile с пином под docker/ сверяется сам, без списка: подъём пина — один
PR на все Dockerfile сразу.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
_CI = REPO / "tests" / "ci"
if str(_CI) not in sys.path:
    sys.path.insert(0, str(_CI))

from dialog_core_pin.guard import pin_from_dockerfile  # noqa: E402

_PIN_RE = re.compile(r"rob_box_dialog_core@([\w.]+)")
_VOICE = REPO / "docker" / "sound" / "voice_assistant" / "Dockerfile"
_TELEGRAM = REPO / "docker" / "sound" / "telegram_bot" / "Dockerfile"


def test_voice_and_telegram_pin_the_same_core_tag() -> None:
    """Оба образа несут один тег. Эталон читается из voice, второго хардкода нет."""
    pin = pin_from_dockerfile(REPO)
    voice = _PIN_RE.search(_VOICE.read_text(encoding="utf-8"))
    telegram = _PIN_RE.search(_TELEGRAM.read_text(encoding="utf-8"))
    assert voice and telegram, "пин rob_box_dialog_core@ пропал из Dockerfile"
    assert voice.group(1) == pin
    assert telegram.group(1) == pin
    assert re.fullmatch(r"v\d+\.\d+\.\d+", pin), pin


def test_guard_refuses_diverged_pins(tmp_path: Path) -> None:
    """Разошедшиеся пины — SystemExit, а не тихий пропуск."""
    voice_dir = tmp_path / "docker" / "sound" / "voice_assistant"
    telegram_dir = tmp_path / "docker" / "sound" / "telegram_bot"
    voice_dir.mkdir(parents=True)
    telegram_dir.mkdir(parents=True)
    (voice_dir / "Dockerfile").write_text(
        "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v9.9.9\n",
        encoding="utf-8",
    )
    (telegram_dir / "Dockerfile").write_text(
        "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v0.0.1\n",
        encoding="utf-8",
    )
    with pytest.raises(SystemExit, match="пины ядра разошлись"):
        pin_from_dockerfile(tmp_path)


def _pins_under(root: Path) -> dict[str, set[str]]:
    """Каждый Dockerfile под root/docker с пином ядра -> его теги (путь от root)."""
    found: dict[str, set[str]] = {}
    for path in sorted((root / "docker").rglob("Dockerfile*")):
        tags = set(_PIN_RE.findall(path.read_text(encoding="utf-8", errors="replace")))
        if tags:
            found[path.relative_to(root).as_posix()] = tags
    return found


def _diverged(found: dict[str, set[str]], pin: str) -> dict[str, list[str]]:
    return {name: sorted(tags) for name, tags in found.items() if tags != {pin}}


def test_every_dockerfile_that_installs_the_core_pins_the_same_tag() -> None:
    """Любой Dockerfile под docker/ с пином ядра несёт тот же тег, что voice_assistant."""
    pin = pin_from_dockerfile(REPO)
    found = _pins_under(REPO)
    assert "docker/sound/voice_assistant/Dockerfile" in found, found
    assert not _diverged(found, pin), f"пин ядра расходится с voice_assistant ({pin}): {_diverged(found, pin)}"


def test_a_new_dockerfile_with_another_tag_is_caught(tmp_path: Path) -> None:
    """Сверка не по списку: третий образ с другим тегом виден так же, как telegram."""
    images = (("sound/voice_assistant", "v1.2.3"), ("sound/telegram_bot", "v1.2.3"), ("vision/led_matrix", "v1.2.2"))
    for image, tag in images:
        directory = tmp_path / "docker" / image
        directory.mkdir(parents=True)
        (directory / "Dockerfile").write_text(
            f'RUN pip install "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@{tag}"\n',
            encoding="utf-8",
        )
    assert _diverged(_pins_under(tmp_path), "v1.2.3") == {"docker/vision/led_matrix/Dockerfile": ["v1.2.2"]}
