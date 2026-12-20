"""Zenoh в образах ROS 2 Lyrical: rmw_zenoh_cpp — из ROS APT своего дистрибутива, без .deb Humble.

На Humble базы ставили закреплённую серию rmw_zenoh_cpp 0.1.11 из ``docker/base/vendor`` (#5242: zenoh 1.10.1 с
исправлениями), и этот тест следил, чтобы APT не подменил её архивной сборкой. Образы Lyrical берут
``ros-lyrical-rmw-zenoh-cpp`` 0.10.x из ROS APT для Resolute: его ``zenoh_cpp_vendor`` собран из того же коммита
zenoh ``9fcd9cb5`` («zenoh-c 1.10.1 plus few fixes, including eclipse-zenoh/zenoh#2779»), что и закреплённая
серия Humble, — отдельные .deb не нужны. После перевода робота на Lyrical (#6302) каталог ``docker/base/vendor``
и ``docker/base/scripts/download_rmw_debs.sh`` удалены; серия Humble осталась в ветке ``rollback/humble-2026-12-20``.

Тест следит за другим: каждая база с ``RMW_IMPLEMENTATION=rmw_zenoh_cpp`` ставит rmw_zenoh_cpp из APT того же
дистрибутива, что и сама, не тянет пакеты Humble и ищет библиотеки zenoh в своём ``/opt/ros/<дистрибутив>``.
Смешанный граф Humble + Lyrical данных не даёт (хэш типа в ключе топика: ``TypeHashNotSupported`` против
``RIHS01_…``), поэтому .deb Humble в образе Lyrical — ошибка, а не запасной путь.
"""

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / "docker/base"
DISTRO = r"(?:lyrical|\$\{ROS_DISTRO\})"
IMAGES = (
    "docker/base/Dockerfile.ros2-zenoh",
    "docker/base/Dockerfile.depthai",
    "docker/base/Dockerfile.rtabmap",
    "docker/sim/Dockerfile",
)


def _code(dockerfile: str) -> str:
    """Текст Dockerfile без строк-комментариев: в комментариях Humble упоминается как история."""
    content = (ROOT / dockerfile).read_text(encoding="utf-8")
    return "\n".join(line for line in content.splitlines() if not line.lstrip().startswith("#"))


@pytest.mark.parametrize("dockerfile", IMAGES)
def test_lyrical_image_takes_rmw_zenoh_from_its_own_ros_apt(dockerfile: str) -> None:
    code = _code(dockerfile)
    assert re.search(r"\bRMW_IMPLEMENTATION=rmw_zenoh_cpp\b", code), f"{dockerfile}: RMW не rmw_zenoh_cpp"
    assert re.search(rf"\bros-{DISTRO}-rmw-zenoh-cpp\b", code), (
        f"{dockerfile}: rmw_zenoh_cpp должен ставиться из ROS APT Lyrical (ros-lyrical-rmw-zenoh-cpp)"
    )


@pytest.mark.parametrize("dockerfile", IMAGES)
def test_lyrical_image_does_not_pull_humble_zenoh_packages(dockerfile: str) -> None:
    code = _code(dockerfile)
    assert "/tmp/rmw-zenoh-vendor/" not in code, f"{dockerfile}: .deb Humble из docker/base/vendor в образе Lyrical"
    assert not re.search(r"\bros-humble-", code), f"{dockerfile}: пакеты ros-humble-* в образе Lyrical"
    assert "/opt/ros/humble" not in code, f"{dockerfile}: путь /opt/ros/humble в образе Lyrical"


@pytest.mark.parametrize("dockerfile", IMAGES)
def test_zenoh_libraries_are_looked_up_in_the_same_distro(dockerfile: str) -> None:
    paths = re.findall(r"/opt/ros/([^/\s:\"']+)/opt/zenoh_cpp_vendor/lib", _code(dockerfile))
    assert all(re.fullmatch(DISTRO, distro) for distro in paths), (dockerfile, paths)


def test_no_vendored_debs_next_to_base_images() -> None:
    """Базы берут пакеты из APT: .deb рядом с ними — возврат закрепления серии, его надо решать заново, а не тихо."""
    debs = sorted(str(path.relative_to(ROOT)) for path in BASE.rglob("*.deb"))
    assert not debs, debs
