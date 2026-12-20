"""Мост метки станции -> ``detected_dock_pose`` (докстанция, #6302): ядро без ROS-рантайма."""

import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml

from rob_box_perception.dock_tag_pose import dock_tag_pose, DockTagPose, tag_frame

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
NODE = PKG / 'rob_box_perception' / 'dock_tag_pose_node.py'
APRILTAG_CONFIG = REPO / 'docker' / 'vision' / 'config' / 'apriltag' / 'apriltag_config.yaml'
CAMERA = 'camera_color_optical_frame'
STAMP = NS(sec=12, nanosec=5)


def _tf(child, parent=CAMERA, xyz=(1.2, -0.1, 0.9), q=(0.0, 0.0, 0.0, 1.0), stamp=STAMP):
    """TransformStamped из сообщения /tf - те же поля, что у geometry_msgs."""
    return NS(
        header=NS(frame_id=parent, stamp=stamp),
        child_frame_id=child,
        transform=NS(
            translation=NS(x=xyz[0], y=xyz[1], z=xyz[2]),
            rotation=NS(x=q[0], y=q[1], z=q[2], w=q[3]),
        ),
    )


@pytest.mark.parametrize('family', ['36h11', 'tag36h11', ' tag36h11 '])
def test_tag_frame_is_named_as_apriltag_ros_names_it(family):
    # AprilTagNode.cpp: child_frame_id = family->name + ":" + id, а family->name - "tag36h11"
    assert tag_frame(family, 21) == 'tag36h11:21'


@pytest.mark.parametrize('family, tag_id', [('', 1), ('36h11', -1)])
def test_tag_frame_refuses_an_unset_tag(family, tag_id):
    with pytest.raises(ValueError):
        tag_frame(family, tag_id)


def test_dock_tag_pose_is_the_tag_transform_in_the_camera_frame_at_the_frame_time():
    message = [_tf('base_link', parent='odom'), _tf('tag36h11:21'), _tf('tag36h11:0')]
    pose = dock_tag_pose(message, 'tag36h11:0')
    assert pose == DockTagPose(CAMERA, STAMP, (1.2, -0.1, 0.9), (0.0, 0.0, 0.0, 1.0))


def test_no_dock_tag_in_the_message_gives_no_pose():
    others = [_tf('base_link', parent='odom'), _tf('tag36h11:21')]
    assert dock_tag_pose(others, 'tag36h11:0') is None
    assert dock_tag_pose([], 'tag36h11:0') is None


def test_the_last_transform_of_the_tag_in_a_message_wins():
    later = NS(sec=12, nanosec=9)
    message = [
        _tf('tag36h11:0', xyz=(1.0, 0.0, 0.0)),
        _tf('tag36h11:0', xyz=(2.0, 0.0, 0.0), stamp=later),
    ]
    pose = dock_tag_pose(message, 'tag36h11:0')
    assert pose.position == (2.0, 0.0, 0.0) and pose.stamp is later


def test_robot_detector_family_gives_the_frames_the_bridge_looks_for():
    config = yaml.safe_load(APRILTAG_CONFIG.read_text(encoding='utf-8'))
    params = config['apriltag']['ros__parameters']
    assert tag_frame(params['family'], 7) == 'tag36h11:7'
    # список tag.ids выбрасывает все метки не из списка (AprilTagNode.cpp:241): rtabmap остался бы
    # без меток
    assert 'tag' not in params, 'tag.ids в конфиге детектора OAK-D отрезает остальные метки'


def test_node_reads_tf_messages_directly_without_a_tf2_buffer():
    source = NODE.read_text(encoding='utf-8')
    tree = ast.parse(source)
    declared = {}
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, 'attr', None) == 'declare_parameter':
            name, default = (ast.literal_eval(arg) for arg in call.args[:2])
            declared[name] = default
    # SimpleChargingDock (use_external_detection_pose) слушает detected_dock_pose в своём
    # пространстве имён
    assert declared['output_topic'] == 'detected_dock_pose'
    assert declared['tf_topic'] == '/tf'
    assert declared['tag_id'] == -1, 'без явного id узел не должен угадывать метку станции'
    assert declared['family'] == 'tag36h11'
    # буфер tf2 в симе отставал от метки на ~1 с - поиска в буфере быть не должно
    assert 'TransformListener' not in source and 'lookup_transform' not in source
