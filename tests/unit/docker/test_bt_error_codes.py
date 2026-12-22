"""Коды отказа действий доходят до итога цели Nav2 1.5 (#6302, #6472).

bt_navigator 1.5.4 кладёт в итог ``NavigateToPose``/``NavigateThroughPoses`` код и текст отказа только с доски:
``BtActionServer::populateErrorCode`` читает ключи ``<префикс>_error_code`` и ``<префикс>_error_msg`` по списку
``error_code_name_prefixes``. Узел действия пишет туда, только если в XML переназначен его порт ``error_code_id`` /
``error_msg``: у портов нет умолчания (``BtActionNode::providedBasicPorts``). Без этого цель на роботе проваливалась
с ``error_code:0`` и пустым текстом (сим ``t1b-0f996a7-dead_end``, цель ``back_in``: срывы ``follow_path`` 104/105,
``backup`` 714, ``drive_on_heading`` 723, ``spin`` 703 — а итог ``Goal failed error_code:0 error_msg:''``), и консоль не
могла назвать причину («СДАЛСЯ: нет пути» на коде 208).

Порт, которого узел не объявил, BT.CPP не прощает: дерево не грузится. Поэтому порты — только у узлов действий Nav2,
и это сверяется с исходниками закреплённого Nav2 1.5.4.

Модуль робота не трогает и Nav2 не собирает.
"""

from __future__ import annotations

import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
TREES_DIR = REPO / "docker" / "main" / "config" / "nav2" / "behavior_trees"
TREES = ("navigate_to_pose_w_replanning.xml", "navigate_through_poses.xml")
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
PINNED_COMMIT = "c98a7dbad3e9b5f196cdc8b6384b3355d311150d"  # Nav2 1.5.4, Lyrical (#6302)
UPSTREAM = f"https://raw.githubusercontent.com/ros-navigation/navigation2/{PINNED_COMMIT}/"

# Узел действия Nav2 → префикс ключей доски, как в штатных деревьях 1.5.4
# (nav2_bt_navigator/behavior_trees/navigate_*_w_replanning_and_recovery.xml).
ACTION_PREFIX = {
    "ComputePathToPose": "compute_path",
    "ComputePathThroughPoses": "compute_path",
    "FollowPath": "follow_path",
    "BackUp": "backup",
    "DriveOnHeading": "drive_on_heading",
    "Spin": "spin",
    "Wait": "wait",
}
# Заголовки узлов в nav2_behavior_tree 1.5.4: порты error_code_id/error_msg у них из providedBasicPorts.
ACTION_HEADER = {
    "ComputePathToPose": "compute_path_to_pose_action.hpp",
    "ComputePathThroughPoses": "compute_path_through_poses_action.hpp",
    "FollowPath": "follow_path_action.hpp",
    "BackUp": "back_up_action.hpp",
    "DriveOnHeading": "drive_on_heading_action.hpp",
    "Spin": "spin_action.hpp",
    "Wait": "wait_action.hpp",
}


def _tree_nodes(name: str) -> list[ET.Element]:
    root = ET.parse(TREES_DIR / name).getroot()
    return list(root.iter())


def _prefixes_param() -> list[str]:
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    return doc["bt_navigator"]["ros__parameters"]["error_code_name_prefixes"]


@pytest.mark.parametrize("tree", TREES)
def test_every_action_writes_its_code_and_text_to_the_blackboard(tree: str):
    actions = [node for node in _tree_nodes(tree) if node.tag in ACTION_PREFIX]
    assert actions, f"{tree}: нет узлов действий Nav2"
    for node in actions:
        prefix = ACTION_PREFIX[node.tag]
        assert node.get("error_code_id") == f"{{{prefix}_error_code}}", (tree, node.tag, node.attrib)
        assert node.get("error_msg") == f"{{{prefix}_error_msg}}", (tree, node.tag, node.attrib)


@pytest.mark.parametrize("tree", TREES)
def test_error_ports_only_on_nav2_action_nodes(tree: str):
    """ClearEntireCostmap, свои узлы, условия и декораторы этих портов не объявляют: с ними дерево не загрузится."""
    for node in _tree_nodes(tree):
        if node.tag in ACTION_PREFIX:
            continue
        assert "error_code_id" not in node.attrib, (tree, node.tag)
        assert "error_msg" not in node.attrib, (tree, node.tag)


def test_navigator_reads_every_prefix_the_trees_write():
    prefixes = _prefixes_param()
    assert len(prefixes) == len(set(prefixes))
    written = {ACTION_PREFIX[node.tag] for tree in TREES for node in _tree_nodes(tree) if node.tag in ACTION_PREFIX}
    assert written <= set(prefixes), written - set(prefixes)
    # Префикс без единого узла-писателя — мёртвый ключ: список держим равным тому, что пишут деревья.
    assert set(prefixes) == written


def test_pinned_nav2_declares_the_ports_and_reads_the_blackboard():
    """Сверка с закреплённым Nav2 1.5.4 (нужна сеть)."""
    sources: dict[str, str] = {}
    relatives = [
        "nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp",
        "nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp",
        *[
            f"nav2_behavior_tree/include/nav2_behavior_tree/plugins/action/{header}"
            for header in ACTION_HEADER.values()
        ],
    ]
    for rel in relatives:
        try:
            with urllib.request.urlopen(UPSTREAM + rel, timeout=30) as resp:
                sources[rel] = resp.read().decode("utf-8")
        except Exception as exc:  # noqa: BLE001 — честный отказ, если upstream недоступен
            pytest.fail(f"could not fetch pinned Nav2 source {rel}: {exc}")

    basic = sources["nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp"]
    ports = basic[basic.index("static BT::PortsList providedBasicPorts"):]
    ports = ports[: ports.index("return basic;")]
    assert 'BT::OutputPort<uint16_t>("error_code_id"' in ports
    assert 'BT::OutputPort<std::string>("error_msg"' in ports

    for tag, header in ACTION_HEADER.items():
        text = sources[f"nav2_behavior_tree/include/nav2_behavior_tree/plugins/action/{header}"]
        assert "providedBasicPorts(" in text, (tag, header)

    server = sources["nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp"]
    populate = server[server.index("::populateErrorCode("):]
    assert 'error_code_name_prefix + "_error_code"' in populate
    assert 'error_code_name_prefix + "_error_msg"' in populate
    # Ключи чистятся в конце каждой цели: следующая цель начинает с NONE.
    assert "cleanErrorCodes();" in server
