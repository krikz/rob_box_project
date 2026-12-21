"""``pal_statistics`` в образе ``ros2-control`` — с опросом 200 Гц вместо 2000 Гц (#6302, доска KEK 17:07Z).

controller_manager 6.14 безусловно запускает два потока публикации статистики (introspection и ``~/statistics``), а
поток ``pal_statistics`` ждёт данных опросом ``rclcpp::WallRate rate(2000)`` — 2000 пробуждений в секунду на поток,
даже без подписчиков. На Main Pi два этих потока ели вдвое больше ЦП, чем сам цикл колёс (``top -H``: по 3:00 за час
против 0:54 у RT-потока). Образ пересобирает библиотеку той же версии с одной правкой константы; заголовки сверяются
с установленными, версия пакета в apt — в обеих стадиях.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DOCKERFILE = ROOT / "docker" / "main" / "ros2_control" / "Dockerfile"


def _instructions() -> list:
    """Инструкции Dockerfile одной строкой каждая, без комментариев и продолжений строк."""
    lines = [line for line in DOCKERFILE.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _stages() -> tuple:
    instructions = _instructions()
    runtime = max(n for n, i in enumerate(instructions) if i.startswith("FROM "))
    return instructions[:runtime], instructions[runtime:]


def test_builder_rebuilds_the_packaged_version_with_a_slower_poll() -> None:
    builder, _ = _stages()
    build = [i for i in builder if i.startswith("RUN ") and "pal_statistics" in i]
    assert len(build) == 1, "одна сборка pal_statistics в builder-стадии"
    command = build[0]
    # Версия — как у пакета в образе, архив — по sha256.
    assert "dpkg-query -W -f='${Version}' ros-lyrical-pal-statistics" in command
    assert '"$PAL_STATISTICS_VERSION"-*) ;;' in command and "exit 1" in command
    assert 'sha256sum -c -' in command
    # Ровно одна правка: опрос 2000 → 200 Гц, и проверка, что она легла.
    assert "s/rclcpp::WallRate rate(2000);/rclcpp::WallRate rate(200);/" in command
    assert "grep -q 'rclcpp::WallRate rate(200);'" in command
    # Заголовки — те же, что установлены: controller_manager собран против них.
    assert 'cmp -s "/ws_pal/src/pal_statistics/include/$header" "/opt/ros/lyrical/include/pal_statistics/$header"' in command
    assert "colcon build --packages-select pal_statistics" in command


def test_versions_are_pinned_once_per_stage() -> None:
    text = DOCKERFILE.read_text(encoding="utf-8")
    versions = re.findall(r"^ARG PAL_STATISTICS_VERSION=(\S+)$", text, flags=re.MULTILINE)
    assert len(versions) == 2 and len(set(versions)) == 1, versions
    assert re.fullmatch(r"\d+\.\d+\.\d+", versions[0])
    digests = re.findall(r"^ARG PAL_STATISTICS_SHA256=(\S+)$", text, flags=re.MULTILINE)
    assert len(digests) == 1 and re.fullmatch(r"[0-9a-f]{64}", digests[0]), digests


def test_runtime_takes_the_rebuilt_library_and_checks_the_package_version() -> None:
    _, runtime = _stages()
    copy = [n for n, i in enumerate(runtime) if i.startswith("COPY --from=builder /ws_pal/")]
    assert copy and runtime[copy[0]] == (
        "COPY --from=builder /ws_pal/install/pal_statistics/lib/libpal_statistics.so "
        "/opt/ros/lyrical/lib/libpal_statistics.so"
    )
    installs = [n for n, i in enumerate(runtime) if "apt-get install" in i or "dist-upgrade" in i]
    assert installs and max(installs) < copy[0], "apt после копии вернул бы пакетную библиотеку"
    check = runtime[copy[0] + 1]
    assert check.startswith("RUN ") and "dpkg-query -W -f='${Version}' ros-lyrical-pal-statistics" in check
    assert "dpkg --verify ros-lyrical-pal-statistics" in check and "libpal_statistics.so$" in check
