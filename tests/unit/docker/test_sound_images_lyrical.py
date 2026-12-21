"""Образы Sound на Lyrical (Ubuntu 26.04, Python 3.14): что обязано остаться в Dockerfile (#6302).

Ни ``voice-base``, ни ``voice-assistant`` под Lyrical до 19.12.2026 не собирались: правки ветки в их Dockerfile были
механическими. Пробы на Python 3.14.4 дали отказы, каждый из которых сборка сама не ловит или ловит поздно:

- ``pip3 install --upgrade pip "setuptools<68" wheel`` → ``uninstall-no-record-file`` (модули Debian без RECORD).
  Пакеты pip идут в окружение базы ``/opt/robbox-venv`` (``tests/unit/docker/test_base_python_venv.py``);
- у ``numpy==2.2.6`` и ``scipy==1.15.3`` нет колёс cp314 — пара берётся из apt, против неё собран ROS;
- ``libportaudio2`` из Ubuntu 26.04 собран с PulseAudio: без сервера ``Pa_Initialize()`` возвращает -9999, падают
  ``import sounddevice`` и ``pyaudio.PyAudio()`` — ни микрофона, ни звука;
- ``pydub`` без ``audioop`` (убран в Python 3.13) не импортируется — ``sound_node`` не стартует;
- ``ros2 launch`` идёт на ``/usr/bin/python3`` и ядра диалога из окружения не видит: файл запуска голоса падает с
  ``ModuleNotFoundError: No module named 'rob_box_core'`` при зелёной сборке;
- узел, собранный системным colcon, получает шебанг ``/usr/bin/python3`` и пакетов pip не видит.

Сети нет: читаются только файлы репозитория. Сами образы этим тестом не собираются.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SOUND = REPO / "docker" / "sound"
VOICE_BASE = SOUND / "voice_base" / "Dockerfile"
VOICE_ASSISTANT = SOUND / "voice_assistant" / "Dockerfile"
SUPERVISOR = SOUND / "supervisor" / "Dockerfile"
TELEGRAM = SOUND / "telegram_bot" / "Dockerfile"
REQUIREMENTS = SOUND / "voice_base" / "requirements.txt"
PIP_IMAGES = (VOICE_BASE, VOICE_ASSISTANT, TELEGRAM)
SHEBANG = '"#!${VIRTUAL_ENV}/bin/python3"'
NODES = {
    VOICE_ASSISTANT: ("rob_box_voice/dialog_node", "rob_box_voice/tts_node", "rob_box_mcp_tools/mcp_server"),
    SUPERVISOR: ("supervisor_node", "avatar_arbiter"),
    TELEGRAM: ("/ws/install/rob_box_telegram/lib/rob_box_telegram/telegram_node",),
}


def _instructions(dockerfile: Path) -> list[str]:
    """Инструкции Dockerfile без комментариев; продолжение строки через ``\\`` склеено в одну строку."""
    lines = [line for line in dockerfile.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _index(dockerfile: Path, pattern: str) -> int:
    for number, instruction in enumerate(_instructions(dockerfile)):
        if re.search(pattern, instruction):
            return number
    raise AssertionError(f"в {dockerfile.relative_to(REPO)} нет инструкции по шаблону {pattern!r}")


def _requirements() -> list[str]:
    """Требования voice_base/requirements.txt без комментариев и опций pip."""
    found = []
    for raw in REQUIREMENTS.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if line and not line.startswith("-"):
            found.append(line)
    return found


def _name(requirement: str) -> str:
    return re.split(r"[<>=!~\[ ]", requirement, maxsplit=1)[0].lower().replace("_", "-")


@pytest.mark.parametrize("dockerfile", PIP_IMAGES, ids=lambda path: path.parent.name)
def test_pip_installs_into_the_base_environment(dockerfile: Path) -> None:
    pip_lines = [line for line in _instructions(dockerfile) if re.search(r"\bpip3? install\b", line)]
    assert pip_lines, f"{dockerfile.relative_to(REPO)}: установок pip нет - тест читает не тот файл?"
    for line in pip_lines:
        install = line.split("&&")[0] if line.startswith("RUN pip") else line
        assert "--break-system-packages" not in line, f"без окружения pip обязан упасть на PEP 668, а не писать в систему: {line}"
        assert "--upgrade pip" not in line and "setuptools>=" not in line, f"pip и setuptools из apt не обновляются: {line}"
        for flag in ("--prefix", "--target", "--user"):
            assert flag not in install, f"{flag} уводит пакеты мимо окружения: {line}"


def test_voice_base_checks_the_environment_before_the_first_pip_install() -> None:
    check = _index(VOICE_BASE, r'\$\{VIRTUAL_ENV:\?')
    first_pip = _index(VOICE_BASE, r"\bpip3 install\b")
    assert check < first_pip, "проверка окружения базы стоит после установки pip"
    line = _instructions(VOICE_BASE)[check]
    for command in ("pip3", "colcon"):
        assert f'"$(command -v {command})" = "${{VIRTUAL_ENV}}/bin/{command}"' in line, (
            f"{command} обязан быть из окружения: иначе pip упрётся в PEP 668, а узлы соберутся под /usr/bin/python3"
        )
    assert "setup.py install" not in "\n".join(_instructions(VOICE_BASE)), (
        "setup.py install с setuptools Ubuntu 26.04 падает (install_layout) - ставить pip'ом"
    )


def test_ros2_cli_runs_in_the_environment() -> None:
    """``ros2 launch`` читает файл запуска в своём процессе: на системном Python ядро диалога не импортируется.

    Обёртку ``ros2`` и порядок ``PATH`` даёт база (``test_base_python_venv.py``); образы голоса проверяют итог там,
    где он нужен: после ``source setup.sh`` и на настоящем файле запуска.
    """
    check = _index(VOICE_BASE, r'"\$\(command -v ros2\)" = "\$\{VIRTUAL_ENV\}/bin/ros2"')
    assert ". /opt/ros/${ROS_DISTRO}/setup.sh" in _instructions(VOICE_BASE)[check], (
        "проверка идёт после source: setup-скрипт ROS не должен вернуть /opt/ros/<дистрибутив>/bin вперёд окружения"
    )
    assert check < _index(VOICE_BASE, r"\bpip3 install\b"), "проверка ros2 стоит до тяжёлых слоёв pip"
    start_script = (SOUND / "scripts" / "voice_assistant" / "start_voice_assistant.sh").read_text(encoding="utf-8")
    launch_files = set(re.findall(r"^\s*exec ros2 launch (\S+)", start_script, re.M))
    assert launch_files == {"/config/voice_assistant/voice_assistant_headless.launch.py"}, (
        f"стартовый скрипт запускает другой файл - сторож в Dockerfile обязан смениться с ним: {launch_files}"
    )
    launch_file = launch_files.pop()
    guard = _instructions(VOICE_ASSISTANT)[_index(VOICE_ASSISTANT, rf"ros2 launch {re.escape(launch_file)} --show-args")]
    assert guard.startswith("RUN --mount=type=bind,source=docker/sound/config/voice_assistant,target=/config/voice_assistant "), (
        f"файл запуска на роботе приходит томом /config - сборка подключает его из контекста по тому же пути: {guard}"
    )
    assert ". /ws/install/setup.sh" in guard and 'test "$(command -v ros2)" = "${VIRTUAL_ENV}/bin/ros2"' in guard, guard
    assert _index(VOICE_ASSISTANT, r"colcon build") < _index(VOICE_ASSISTANT, r"--show-args"), (
        "файл запуска читается после сборки узлов"
    )
    assert (SOUND / "config" / "voice_assistant" / "voice_assistant_headless.launch.py").is_file()


def test_numpy_and_scipy_come_from_apt_as_a_pair() -> None:
    apt = " ".join(line for line in _instructions(VOICE_BASE) if "apt-get install" in line)
    for package in ("python3-numpy", "python3-scipy"):
        assert re.search(rf"\b{package}\b", apt), f"нет {package} в apt: у пинов pip Humble колёс cp314 нет"
    names = [_name(line) for line in _requirements()]
    assert "numpy" not in names and "scipy" not in names, (
        "numpy и scipy в requirements.txt: pip поставит в окружение свою пару поверх той, против которой собран ROS"
    )
    guard = _instructions(VOICE_BASE)[_index(VOICE_BASE, r"pip3 install .*-r /tmp/requirements\.txt")]
    assert "/usr/lib/python3/dist-packages/" in guard and "numpy.__file__.startswith(apt)" in guard, guard
    assert "scipy.__file__.startswith(apt)" in guard and "import numpy, scipy, scipy.signal" in guard, guard


def test_portaudio_is_built_without_pulseaudio_before_the_audio_packages() -> None:
    instructions = _instructions(VOICE_BASE)
    assert any(re.fullmatch(r"ARG PORTAUDIO_SHA=[0-9a-f]{40}", line) for line in instructions), "ревизия PortAudio не закреплена"
    build = _index(VOICE_BASE, r"github\.com/PortAudio/portaudio")
    line = instructions[build]
    assert "-DPA_USE_PULSEAUDIO=OFF" in line and "-DCMAKE_INSTALL_PREFIX=/usr/local" in line, line
    assert 'test "$(git rev-parse HEAD)" = "${PORTAUDIO_SHA}"' in line and "ldconfig" in line, line
    assert "! ldd /usr/local/lib/libportaudio.so.2 | grep -E 'pulse|sndio'" in line, line
    requirements = _index(VOICE_BASE, r"pip3 install .*-r /tmp/requirements\.txt")
    assert build < requirements, "pyaudio собирается pip'ом уже против PortAudio без PulseAudio"
    guard = instructions[requirements]
    assert "import sounddevice, pyaudio" in guard and "pyaudio.PyAudio().terminate()" in guard, (
        f"сборка сама проверяет, что PortAudio поднимается без сервера PulseAudio: {guard}"
    )


def test_requirements_carry_what_python_314_needs() -> None:
    requirements = _requirements()
    names = [_name(line) for line in requirements]
    assert "pydub" in names and "audioop-lts" in names, "pydub без audioop-lts на Python 3.13+ не импортируется"
    protobuf = next(line for line in requirements if _name(line) == "protobuf")
    assert "<7" in protobuf and ">=6" in protobuf, (
        f"без рамки yandexcloud (protobuf<7) pip перебирает версии десятками минут: {protobuf}"
    )
    for pinned in ("torch", "torchaudio"):
        line = next(line for line in requirements if _name(line) == pinned)
        assert re.fullmatch(rf"{pinned}==[\d.]+\+cpu", line), f"пин CPU-колеса (#2609): {line}"
    guard = _instructions(VOICE_BASE)[_index(VOICE_BASE, r"pip3 install .*-r /tmp/requirements\.txt")]
    assert "import torch, torchaudio" in guard and "torch.version.cuda is None" in guard and "x @ x.T" in guard, (
        f"сборка сама проверяет колесо torch на своей платформе (cp314, aarch64): {guard}"
    )


@pytest.mark.parametrize("dockerfile", NODES, ids=lambda path: path.parent.name)
def test_nodes_are_built_by_the_environment_interpreter(dockerfile: Path) -> None:
    instructions = _instructions(dockerfile)
    build = instructions[_index(dockerfile, r"colcon build")]
    assert not re.search(r"(/usr/bin/|python3 -m )colcon", build), f"colcon берётся из PATH - там обёртка окружения: {build}"
    assert f"grep -qxF {SHEBANG}" in build, (
        "слой сборки сверяет первую строку узла: с шебангом /usr/bin/python3 образ соберётся, а узел не увидит пакеты "
        f"pip: {build}"
    )
    for node in NODES[dockerfile]:
        assert node in build, f"{node} не проверяется после сборки: {build}"


def test_voice_assistant_does_not_hardcode_the_packages_directory() -> None:
    """conf.json и темы renardo ищутся от места установки пакета: в окружении это не /usr/local/lib/python3.X."""
    text = "\n".join(_instructions(VOICE_ASSISTANT))
    assert not re.search(r"/usr/local/lib/python3\.\d+", text), "зашитый каталог пакетов pip"
    assert 'importlib.util.find_spec("renardo_lib")' in text


def test_audio_common_msgs_comes_from_apt_like_the_quest_console() -> None:
    """#6408: на Lyrical хэш типа входит в ключ топика - у голоса и консоли ``quest`` один источник
    ``audio_common_msgs``, apt. Сборка из ``git clone`` ветки ``ros2`` без закрепа (и ``rosdep update`` в сети) сменила
    бы хэш при чужой правке ``.msg`` - голос и консоль перестали бы слышать друг друга без единой ошибки."""
    instructions = _instructions(VOICE_BASE)
    package = "ros-${ROS_DISTRO}-audio-common-msgs"
    assert package in " ".join(line for line in instructions if "apt-get install" in line), "audio_common_msgs не из apt"
    quest = _instructions(REPO / "docker" / "site" / "quest" / "Dockerfile")
    assert package in " ".join(line for line in quest if "apt-get install" in line), "у консоли quest другой источник"
    text = "\n".join(instructions)
    assert "audio_common.git" not in text and "rosdep" not in text, "сборка audio_common_msgs из исходников вернулась"
    workspace = instructions[_index(VOICE_BASE, r"colcon build")]
    assert "test -f /ws/install/setup.sh" in workspace, f"voice-assistant на сборке читает /ws/install/setup.sh: {workspace}"
    assert 'test "$(ros2 pkg prefix audio_common_msgs)" = "/opt/ros/${ROS_DISTRO}"' in workspace, workspace
    assistant = _instructions(VOICE_ASSISTANT)
    assert ". /ws/install/setup.sh" in assistant[_index(VOICE_ASSISTANT, r"colcon build")], (
        "voice-assistant собирает узлы поверх рабочего пространства voice-base"
    )


def test_pyusb_is_pinned_to_what_runs_on_the_robot() -> None:
    """#6403: на роботе работает ``pyusb`` 1.0.2 (чтение DOA/VAD и кольцо — строка 4 ``trial_checks.sh`` PASS 20.12).
    Раньше её ставил ``requirements.txt`` незакреплённого клона ``usb_4_mic_array`` поверх нашего ``pyusb`` без версии —
    вместе с ``click==7.0`` против ``yandex-ai-studio-sdk`` (``click>=8``). Теперь версия одна и записана там, где её
    ставят: оба образа голоса и объявление пакета."""
    paths = (
        SOUND / "voice_base" / "requirements.txt",
        SOUND / "voice_assistant" / "requirements.txt",
        REPO / "src" / "rob_box_voice" / "requirements.txt",
    )
    for path in paths:
        pins = [
            line.split("#", 1)[0].strip()
            for line in path.read_text(encoding="utf-8").splitlines()
            if line.split("#", 1)[0].strip().lower().startswith("pyusb")
        ]
        assert pins == ["pyusb==1.0.2"], f"{path.relative_to(REPO)}: {pins}"
    assert not [line for line in _requirements() if line.lower().startswith("click")], "click в voice-base закреплять незачем"


def test_voice_image_has_no_pixel_ring_and_the_ring_has_one_owner() -> None:
    """#6407: ``pixel_ring`` стоял в образе без ``spidev`` и не импортировался ни на Humble, ни на Lyrical - его ветка
    в ``ReSpeakerInterface`` не исполнялась. Кольцом ReSpeaker управляет ``led_node`` (``PixelRingLite`` по USB);
    ``pixel_ring`` с зависимостями стал бы вторым источником команд кольцу."""
    text = "\n".join(_instructions(VOICE_BASE))
    assert "pixel_ring" not in text and "spidev" not in text, "pixel_ring вернулся в образ голоса"
    assert "usb_4_mic_array" not in text, "клон usb_4_mic_array вернулся в образ голоса (#6403)"
    interface = REPO / "src" / "rob_box_voice" / "rob_box_voice" / "utils" / "respeaker_interface.py"
    code = [line for line in interface.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    assert not any("pixel_ring" in line for line in code), "ReSpeakerInterface снова трогает кольцо"
    led_node = REPO / "src" / "rob_box_voice" / "rob_box_voice" / "led_node.py"
    assert "PixelRingLite()" in led_node.read_text(encoding="utf-8"), "кольцо ведёт led_node"
