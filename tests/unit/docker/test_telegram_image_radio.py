"""Регресс #6408: образ telegram-bot несёт audio_common_msgs, иначе рация /radio (AV-23, #1915) выключена.

``telegram_node.py`` импортирует ``audio_common_msgs.msg.AudioData`` мягко: без пакета узел стартует, пишет в журнал
«audio_common_msgs недоступен — /radio выключен» и живёт без рации. Так было на роботе 19.12 и 21.12.2026: в apt-слое
образа пакета не было. Слушатель ``/avatar/voice_in`` — ``sound_node`` в ``voice-assistant``; на Lyrical хэш типа
входит в ключ топика, поэтому оба образа берут пакет из одного источника — apt (``voice-base`` с #6596).

Сети нет: читаются только Dockerfile. Сборка образа этим тестом не запускается.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
SOUND = REPO / "docker" / "sound"
TELEGRAM = SOUND / "telegram_bot" / "Dockerfile"
VOICE_BASE = SOUND / "voice_base" / "Dockerfile"
APT_PACKAGE = "ros-${ROS_DISTRO}-audio-common-msgs"


def _instructions(dockerfile: Path) -> list[str]:
    """Инструкции без комментариев; продолжение строки через ``\\`` склеено в одну строку."""
    lines = [line for line in dockerfile.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _apt_layers(dockerfile: Path) -> list[str]:
    return [line for line in _instructions(dockerfile) if line.startswith("RUN") and "apt-get install" in line]


def test_telegram_apt_layer_installs_audio_common_msgs() -> None:
    layers = _apt_layers(TELEGRAM)
    assert any(APT_PACKAGE in layer.split() for layer in layers), f"нет {APT_PACKAGE} в apt-слое telegram-bot: {layers}"


def test_audio_common_msgs_comes_from_apt_in_both_ends_of_voice_in() -> None:
    """Публикатор (telegram-bot) и слушатель (voice-base → voice-assistant) — из одного источника."""
    assert any(APT_PACKAGE in layer.split() for layer in _apt_layers(VOICE_BASE)), "voice-base больше не ставит пакет из apt"
    for dockerfile in (TELEGRAM, VOICE_BASE):
        text = "\n".join(_instructions(dockerfile))
        assert "audio_common.git" not in text and "audio_common " not in text, f"{dockerfile}: сборка пакета из исходников"


def test_build_checks_the_package_the_way_the_node_imports_it() -> None:
    """Слой сборки узла проверяет пакет: из /opt/ros и импортируется интерпретатором окружения после setup.sh."""
    build = next(line for line in _instructions(TELEGRAM) if "colcon build" in line)
    assert 'test "$(ros2 pkg prefix audio_common_msgs)" = "/opt/ros/${ROS_DISTRO}"' in build, build
    assert 'python3 -c "from audio_common_msgs.msg import AudioData"' in build, build
    sourced = build.find(". /ws/install/setup.sh")
    assert 0 <= sourced < build.find("from audio_common_msgs.msg import AudioData"), (
        "импорт проверяется после setup.sh, как в узле: иначе /opt/ros не в PYTHONPATH"
    )
