"""Мост метки станции -> ``detected_dock_pose`` (докстанция, #6302): ядро без ROS-рантайма."""

import ast
from pathlib import Path

import pytest
import yaml

from rob_box_perception.dock_tag_pose import dock_tag_pose, DockTagPose, tag_frame

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
NODE = PKG / 'rob_box_perception' / 'dock_tag_pose_node.py'
APRILTAG_CONFIG = REPO / 'docker' / 'vision' / 'config' / 'apriltag' / 'apriltag_config.yaml'
CAMERA = 'camera_color_optical_frame'
STAMP = object()  # метка времени кадра: ядро только передаёт её дальше
FOUND = ((1.2, -0.1, 0.9), (0.0, 0.0, 0.0, 1.0))


class _Tf:

    def __init__(self, found=FOUND):
        self.found, self.calls = found, []

    def __call__(self, parent, child, stamp):
        self.calls.append((parent, child, stamp))
        return self.found


@pytest.mark.parametrize('family', ['36h11', 'tag36h11', ' tag36h11 '])
def test_tag_frame_is_named_as_apriltag_ros_names_it(family):
    # AprilTagNode.cpp: child_frame_id = family->name + ":" + id, а family->name - "tag36h11"
    assert tag_frame(family, 21) == 'tag36h11:21'


@pytest.mark.parametrize('family, tag_id', [('', 1), ('36h11', -1)])
def test_tag_frame_refuses_an_unset_tag(family, tag_id):
    with pytest.raises(ValueError):
        tag_frame(family, tag_id)


def test_no_dock_tag_in_the_frame_gives_no_pose_and_no_tf_lookup():
    tf = _Tf()
    assert dock_tag_pose(CAMERA, STAMP, [21, 22], 7, '36h11', tf) is None
    assert tf.calls == []


def test_dock_tag_pose_is_the_tag_tf_in_the_camera_frame_at_the_frame_time():
    tf = _Tf()
    pose = dock_tag_pose(CAMERA, STAMP, [21, 7], 7, '36h11', tf)
    assert tf.calls == [(CAMERA, 'tag36h11:7', STAMP)]
    assert pose == DockTagPose(CAMERA, STAMP, FOUND[0], FOUND[1])


def test_tag_seen_but_tf_missing_gives_no_pose():
    assert dock_tag_pose(CAMERA, STAMP, [7], 7, '36h11', _Tf(found=None)) is None


def test_robot_detector_family_gives_the_frames_the_bridge_looks_up():
    config = yaml.safe_load(APRILTAG_CONFIG.read_text(encoding='utf-8'))
    params = config['apriltag']['ros__parameters']
    assert tag_frame(params['family'], 7) == 'tag36h11:7'
    # список tag.ids выбрасывает все метки не из списка (AprilTagNode.cpp:241): rtabmap остался бы
    # без меток
    assert 'tag' not in params, 'tag.ids в конфиге детектора OAK-D отрезает остальные метки'


def test_node_defaults_match_opennav_docking():
    tree = ast.parse(NODE.read_text(encoding='utf-8'))
    declared = {}
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, 'attr', None) == 'declare_parameter':
            name, default = (ast.literal_eval(arg) for arg in call.args[:2])
            declared[name] = default
    # SimpleChargingDock (use_external_detection_pose) слушает detected_dock_pose в своём
    # пространстве имён
    assert declared['output_topic'] == 'detected_dock_pose'
    assert declared['detections_topic'] == '/detections'
    assert declared['tag_id'] == -1, 'без явного id узел не должен угадывать метку станции'
    assert declared['family'] == 'tag36h11'
