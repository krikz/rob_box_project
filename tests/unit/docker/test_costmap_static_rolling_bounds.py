"""#6302: статический слой катящейся карты в системе самой карты объявляет только габарит карты.

HIL 22.12.2026 (набор №8): горячая нить ``planner_server`` — 22–27 % ядра Main Pi при окне global_costmap
120 x 120 м и 2,7 % при 40 x 40 м; ``is_path_valid`` 2,5–3,7 раза на цель разворота не дождался ответа за 1 с
(при 40 м — 0–0,5), и каждый такой отказ — лишний перерасчёт пути. Причина в Nav2 1.5 (upstream #6064): ``StaticLayer::updateBounds`` при
``rolling_window`` объявлял границами всё окно на каждом такте — 5,76 млн клеток перекраски и раздувания раз в
секунду под мьютексом карты. В 1.1.20 — только габарит карты. У нас global_frame и кадр карты совпадают
(``map``/``map``), так что габарит карты в системе окна и есть её габарит. Окно 120 м — решение 03.11, его не
трогаем.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_DIR = REPO / "docker" / "main" / "nav2"
PATCH = NAV2_DIR / "costmap_static_rolling_bounds.patch"
DOCKERFILE = NAV2_DIR / "Dockerfile"
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
PINNED_COMMIT = "c98a7dbad3e9b5f196cdc8b6384b3355d311150d"  # Nav2 1.5.4, Lyrical (#6302)
UPSTREAM = f"https://raw.githubusercontent.com/ros-navigation/navigation2/{PINNED_COMMIT}/nav2_costmap_2d"


def _fetch(url: str) -> bytes:
    import urllib.request

    try:
        with urllib.request.urlopen(url, timeout=30) as resp:
            return resp.read()
    except Exception as exc:  # noqa: BLE001 — честный отказ, если апстрим недоступен
        pytest.fail(f"could not fetch pinned Nav2 source: {exc}")


def _added(text: str) -> str:
    return "\n".join(line[1:] for line in text.splitlines() if line.startswith("+") and not line.startswith("+++"))


def _flat_dockerfile() -> str:
    return DOCKERFILE.read_text(encoding="utf-8").replace("\\\n", " ")


def test_light_set_builds_the_layers_and_installs_only_the_plugin_library():
    df = _flat_dockerfile()
    assert "costmap_static_rolling_bounds.patch" in df
    # Патч — в обоих наборах: в списке до ветки full, не внутри неё.
    patches = df[df.index("for patch_file in") : df.index("patch -d /tmp/nav2-fix/src/navigation2")]
    full_branch = patches.index('$(if [ "${NAV2_PATCH_SET}" = full ]')
    assert patches.index("costmap_static_rolling_bounds") < full_branch
    select = df[df.index("--packages-select") : df.index("--cmake-args")]
    assert select.index("nav2_costmap_2d") < select.index("$(if")
    # Версия apt сверяется и в лёгком наборе: liblayers.so из исходников ложится рядом с apt-ядром карты.
    versions = df[df.index("RUN for package in") : df.index("version=$(dpkg-query")]
    assert versions.index("nav2-costmap-2d") < versions.index("$(if")
    install = df[df.index(": install-rebuilt-begin") : df.index(": install-rebuilt-end")]
    layers = install.index("install/nav2_costmap_2d/lib/liblayers.so")
    assert layers < install.index('if [ "${NAV2_PATCH_SET}" = full ]')
    # Ядро и клиент карты в лёгком наборе остаются из apt.
    core = install.index("libnav2_costmap_2d_core.so")
    assert core > install.index('if [ "${NAV2_PATCH_SET}" = full ]')
    # Собранный плагин грузится в образе: dlopen с RTLD_NOW ловит неразрешённые символы.
    dlopen = df[df.index("for plugin in libnav2_navfn_planner.so") : df.index("FAIL: dlopen")]
    assert "liblayers.so" in dlopen


def test_patch_keeps_upstream_bounds_for_another_frame_and_rerenders_the_old_extent():
    added = _added(PATCH.read_text(encoding="utf-8"))
    # Габарит карты — только когда карта в той же системе, что окно; иначе — всё окно, как в 1.5.4.
    assert "if (layered_costmap_->isRolling() && map_frame_ != global_frame_) {" in added
    # Сдвинутая или ужатая карта перекрашивает старый габарит один раз (extra bounds), до resizeMap.
    assert "if (layered_costmap_->isRolling() && map_frame_ == global_frame_ && size_x_ > 0 &&" in added
    assert "origin_x_ + size_x_ * resolution_, origin_y_ + size_y_ * resolution_);" in added
    # Заголовок не трогаем: раскладка класса та же, что у apt-сборки.
    assert ".hpp" not in PATCH.read_text(encoding="utf-8")


def test_robot_global_costmap_is_the_case_the_patch_serves():
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    gc = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert gc["rolling_window"] is True
    assert gc["global_frame"] == "map"
    assert "static_layer" in gc["plugins"]
    # Карта rtabmap — в кадре map (map_frame_id по умолчанию): кадры окна и карты совпадают.
    assert gc["static_layer"]["map_topic"] == "/rtabmap/map"


def test_patch_applies_on_pinned_static_layer(tmp_path: Path):
    """Патч ложится на pinned-исходник без смещения (``--fuzz=0``, как в Dockerfile; нужна сеть)."""
    src = tmp_path / "navigation2"
    dest = src / "nav2_costmap_2d" / "plugins" / "static_layer.cpp"
    dest.parent.mkdir(parents=True)
    dest.write_bytes(_fetch(f"{UPSTREAM}/plugins/static_layer.cpp"))
    result = subprocess.run(
        ["patch", "-p1", "--forward", "--batch", "--fuzz=0"],
        cwd=src,
        input=PATCH.read_text(encoding="utf-8"),
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, f"{result.stdout}{result.stderr}"
    patched = dest.read_text(encoding="utf-8")
    bounds = patched[patched.index("StaticLayer::updateBounds(") : patched.index("StaticLayer::updateFootprint(")]
    # Ветка «всё окно» осталась одна и только для чужого кадра; габарит карты — в else.
    assert bounds.count("master->getSizeInMetersX() / 2.0") == 1
    assert "map_frame_ != global_frame_" in bounds
    assert bounds.index("mapToWorld(x_, y_, wx, wy);") > bounds.index("map_frame_ != global_frame_")
    process = patched[patched.index("StaticLayer::processMap(") : patched.index("StaticLayer::matchSize()")]
    # Старый габарит добавляется до resizeMap, пока origin_x_ и size_x_ ещё прежние.
    rerender = process.index("map_frame_ == global_frame_")
    assert rerender < process.index("    resizeMap(\n      size_x, size_y, new_map.info.resolution,")
