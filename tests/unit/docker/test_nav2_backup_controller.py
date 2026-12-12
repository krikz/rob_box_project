"""Второй контроллер Nav2 — тот же DWB без штрафа за ход назад (#5444).

``controller_server`` держит два экземпляра DWB: ``FollowPath`` — боевой, с критиком ``PreferForward``, и
``FollowPathBackUp`` — для пути, который уходит назад, а разворота перед ним нет («сдай назад», тупик). Критик
штрафует любой ход назад и не знает, куда ведёт путь: стенд разворотов 11.12.2026, 0.8 м назад — 8.6–15.5 с и
7–17 смен знака скорости с ним, 6.5–7.0 с и ни одной без него. Кому достанется путь, решает узел дерева
``WouldSpinOnStall`` (``tests/unit/docker/test_turn_in_place_bt.py``).

Параметры второго блока записаны в ``nav2_params.yaml`` целиком: разборщик параметров ROS 2 якорей YAML не
понимает, а собирать блок при старте контейнера — новая точка отказа у PID 1 nav2. Тест держит, что блоки не
разошлись: настройка DWB, сделанная в одном, обязана попасть в другой.
"""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
TREES = REPO / "docker" / "main" / "config" / "nav2" / "behavior_trees"
SIM_OVERLAYS = REPO / "src" / "rob_box_sim" / "config" / "nav2"
FORWARD = "FollowPath"
BACK_UP = "FollowPathBackUp"
CRITIC = "PreferForward"


def _controller() -> dict:
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]


def test_back_up_controller_is_follow_path_without_the_prefer_forward_critic():
    controller = _controller()
    follow, back_up = controller[FORWARD], controller[BACK_UP]
    expected = {key: value for key, value in follow.items() if not key.startswith(CRITIC + ".")}
    expected["critics"] = [name for name in follow["critics"] if name != CRITIC]
    differing = sorted(
        key for key in set(expected) | set(back_up) if expected.get(key, "нет") != back_up.get(key, "нет")
    )
    assert not differing, f"{BACK_UP} разошёлся с {FORWARD}: {differing}"
    # Ради этого блок и существует: критик есть у боевого и нет у второго.
    assert CRITIC in follow["critics"]
    assert CRITIC not in back_up["critics"]
    assert not [key for key in back_up if key.startswith(CRITIC + ".")]
    # Порядок критиков — порядок, в котором DWB их считает и обрывает оценку (short_circuit): тот же.
    assert back_up["critics"] == [name for name in follow["critics"] if name != CRITIC]


def test_back_up_controller_still_may_drive_backwards_and_forwards():
    """Ход назад у второго контроллера не запрещён и не единственный: путь позади может выйти вперёд."""
    back_up = _controller()[BACK_UP]
    assert back_up["min_vel_x"] < 0.0 < back_up["max_vel_x"]


def test_controller_server_loads_both_and_nothing_else():
    assert _controller()["controller_plugins"] == [FORWARD, BACK_UP]


def test_every_tree_names_a_controller_the_server_has():
    """При двух контроллерах пустое или незнакомое имя сервер отклоняет: FollowPath падает на каждой цели."""
    plugins = _controller()["controller_plugins"]
    seen = 0
    for tree in sorted(TREES.glob("*.xml")):
        for follow in ET.parse(tree).getroot().iter("FollowPath"):
            name = follow.get("controller_id")
            assert name, f"{tree.name}: FollowPath без controller_id"
            seen += 1
            if name.startswith("{"):
                continue  # имя с доски: его пишет узел дерева, проверка — test_turn_in_place_bt.py
            assert name in plugins, f"{tree.name}: контроллера {name} у сервера нет"
    assert seen >= 2


def test_sim_overlays_do_not_drop_the_back_up_controller():
    """Оверлеи сима подменяют параметры FollowPath; список контроллеров они не трогают — иначе дерево сима
    просило бы контроллер, которого нет."""
    for overlay in sorted(SIM_OVERLAYS.glob("*.yaml")):
        document = yaml.safe_load(overlay.read_text(encoding="utf-8")) or {}
        server = (document.get("controller_server") or {}).get("ros__parameters") or {}
        assert "controller_plugins" not in server, overlay.name


def test_params_file_has_no_yaml_anchors():
    """rcl_yaml_param_parser якоря и ссылки YAML не разбирает («Will not support aliasing»): узлы не стартуют."""
    text = "\n".join(line.split("#", 1)[0] for line in PARAMS.read_text(encoding="utf-8").splitlines())
    assert not re.search(r"(^|[\s\[,:])[&*][A-Za-z_]", text)
    assert "<<:" not in text
