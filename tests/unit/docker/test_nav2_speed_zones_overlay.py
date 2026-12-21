"""Оверлей зон скорости ``docker/main/config/nav2/speed_zones.yaml`` читается Nav2 1.5.4 целиком (#6302, C5).

Оверлей включается только с ``NAV2_SPEED_MASK_YAML`` (``start_nav2_direct.sh``), поэтому при обычном старте его ключи
никто не проверяет. Стенд C5 (20.12.2026; образ сима ros-lyrical-nav2-* 1.5.4-1resolute.20261216 и amd64-сборка
боевого образа nav2; боевой ``start_nav2_direct.sh``, кинематический робот, маска с полосой 10): ``configure`` +
``ros2 param list /local_costmap/local_costmap`` — фильтр объявляет ровно :data:`SPEED_FILTER_DECLARED`. Прежний ключ
``filter_mask.mask_topic`` фильтр не объявлял: тему маски он берёт из CostmapFilterInfo.

Фильтр стоит в ``filters``: оверлей не переписывает ``plugins`` local_costmap, и слой, добавленный в nav2_params.yaml,
при включённых зонах не пропадает молча (прежний оверлей держал копию списка слоёв).
"""

import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
NAV2_CONFIG = ROOT / "docker" / "main" / "config" / "nav2"
OVERLAY = NAV2_CONFIG / "speed_zones.yaml"
ROBOT_PARAMS = NAV2_CONFIG / "nav2_params.yaml"
START_SCRIPT = ROOT / "docker" / "main" / "scripts" / "nav2" / "start_nav2_direct.sh"

#: SpeedFilter Nav2 1.5.4, ``filter_mask.*``: costmap_filter.cpp (enabled, filter_info_topic, transform_tolerance),
#: speed_filter.cpp (speed_limit_topic и упреждение по пути), plugin — Costmap2DROS. Замер стенда C5.
SPEED_FILTER_DECLARED = frozenset((
    "enable_path_lookahead", "enabled", "filter_info_topic", "max_decel", "max_lookahead", "min_lookahead",
    "odom_topic", "path_topic", "plugin", "speed_limit_topic", "transform_tolerance",
))


def load(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def local_costmap(params: dict) -> dict:
    return params["local_costmap"]["local_costmap"]["ros__parameters"]


def script_param(node: str, name: str) -> str:
    """Значение ``-p name:=...`` у узла ``-r __node:=node`` в start_nav2_direct.sh."""
    text = START_SCRIPT.read_text(encoding="utf-8")
    block = text[text.index(f"-r __node:={node}"):]
    block = block[:block.index("&")]
    match = re.search(rf"-p {re.escape(name)}:=(\S+)", block)
    assert match, f"{node}: нет -p {name}"
    return match.group(1)


def test_filter_in_filters_and_plugins_untouched():
    overlay = local_costmap(load(OVERLAY))
    assert overlay["filters"] == ["filter_mask"]
    assert "plugins" not in overlay, "оверлей не должен переписывать слои local_costmap из nav2_params.yaml"
    assert overlay["filter_mask"]["plugin"] == "nav2_costmap_2d::SpeedFilter"
    robot = local_costmap(load(ROBOT_PARAMS))
    assert "filter_mask" not in robot.get("plugins", []) and not robot.get("filters"), "зоны по умолчанию выключены"


def test_filter_keys_declared_by_nav2_1_5_4():
    keys = set(local_costmap(load(OVERLAY))["filter_mask"])
    dead = sorted(keys - SPEED_FILTER_DECLARED)
    assert not dead, f"ключи фильтра, которых SpeedFilter 1.5.4 не объявляет (молча не действуют): {dead}"


def test_topics_match_publishers_and_controller():
    params = load(OVERLAY)
    mask = local_costmap(params)["filter_mask"]
    assert mask["filter_info_topic"] == script_param("costmap_filter_info_server", "filter_info_topic")
    assert mask["speed_limit_topic"] == params["controller_server"]["ros__parameters"]["speed_limit_topic"]
    # Тема маски: её называет costmap_filter_info_server, публикует map_server маски (ремап map).
    mask_topic = script_param("costmap_filter_info_server", "mask_topic")
    text = START_SCRIPT.read_text(encoding="utf-8")
    assert f"-r map:={mask_topic.lstrip('/')}" in text
    # Режим SPEED_FILTER_ABSOLUTE (2), значение клетки 0..100 → base + multiplier · клетка, м/с.
    assert script_param("costmap_filter_info_server", "type") == "2"
    assert float(script_param("costmap_filter_info_server", "base")) == 0.0
    assert float(script_param("costmap_filter_info_server", "multiplier")) == 0.01
