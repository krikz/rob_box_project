"""Smoke-тест для launch_factory.make_hailo_node_launch (issue #2658).

Цель — покрыть acceptance-критерии #2658:

- factory возвращает корректный ``launch.LaunchDescription``,
- набор launch-аргументов соответствует контракту vision_hailo /
  vision_face (разные дефолты ``confidence_threshold``, наличие/отсутствие
  ``nms_iou_threshold``, наличие/отсутствие legacy ``input_topic``),
- DRY-инвариант: общая launch-конструкция (11 ``DeclareLaunchArgument`` +
  ``OpaqueFunction`` + ``Node``) существует ровно в одном месте —
  ``rob_box_perception/launch_factory.py``,
- smoke-проверка ``generate_launch_description`` обоих шим-файлов
  (``launch/vision_hailo.launch.py``, ``launch/vision_face.launch.py``)
  возвращает ``LaunchDescription`` (без ROS-runtime — только AST/import).

Тест НЕ требует ``ros2 launch``/runtime — только ``launch`` (Python-пакет,
ставится через ``apt install ros-humble-launch`` или colcon). Если
``launch`` недоступен, тест скипается с понятной диагностикой.
"""

from __future__ import annotations

import importlib
import importlib.util
import sys
from pathlib import Path
from typing import List

import pytest

# Статические проверки DRY-инварианта (Acceptance #1, #4 из issue #2658)
# вынесены в ``test_launch_factory_static.py``, чтобы проходить без
# установленного ROS2-пакета ``launch``. Этот файл — runtime-тесты:
# проверяют, что ``make_hailo_node_launch`` действительно возвращает
# корректный ``LaunchDescription`` с правильным набором аргументов.


# __file__ = src/rob_box_perception/test/test_launch_factory.py.
# .parents[1] = src/rob_box_perception/  (где лежат launch/ и rob_box_perception/).
PKG_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_DIR = PKG_ROOT / 'launch'
# parents[2] = src/ — корень src tree, нужен для импорта rob_box_perception.
SRC_ROOT = Path(__file__).resolve().parents[2]
REPO_ROOT = PKG_ROOT
FACTORY_MODULE = 'rob_box_perception.launch_factory'


def _import_module_from_path(module_name: str, path: Path):
    """Импортировать модуль по абсолютному пути без установки в sys.path."""
    spec = importlib.util.spec_from_file_location(module_name, path)
    assert spec is not None and spec.loader is not None, (
        f'cannot load spec for {module_name} from {path}'
    )
    module = importlib.util.module_from_spec(spec)
    # Регистрируем в sys.modules, чтобы внутри работали относительные импорты.
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


# Runtime-инвариант: общая launch-конструкция (11 ``DeclareLaunchArgument`` +
# ``OpaqueFunction`` + ``Node``) существует ровно в одном месте —
# ``rob_box_perception/launch_factory.py``. Это статическая проверка AST,
# которая живёт здесь как ``test_factory_module_imports`` (импорт factory
# без вызова).


# ---- Ниже — runtime-тесты; требуют установленный ``launch`` Python-пакет. ----
# ``launch`` — это ROS2 пакет (apt: ros-${ROS_DISTRO}-launch). В CI-образе
# ghcr.io/krikz/rob-box-ci:humble он есть, в локальной dev-среде — нет.
# Используем importorskip + дополнительную проверку ``hasattr`` на случай
# namespace-package-заглушки (PEP 420) с тем же именем.

_launch = pytest.importorskip(
    'launch', reason='launch не установлен (ros-humble-launch или pip install).'
)
if not hasattr(_launch, 'LaunchDescription'):
    pytest.skip(
        'launch установлен, но без LaunchDescription (заглушка/namespase-pkg).',
        allow_module_level=True,
    )
launch = _launch


def _load_vision_face_launch():
    return _import_module_from_path(
        'vision_face_launch_smoke',
        LAUNCH_DIR / 'vision_face.launch.py',
    )


def _load_vision_hailo_launch():
    return _import_module_from_path(
        'vision_hailo_launch_smoke',
        LAUNCH_DIR / 'vision_hailo.launch.py',
    )


def _load_factory():
    """Импортировать rob_box_perception.launch_factory через sys.path хак.

    ``rob_box_perception`` — обычный Python-пакет. Добавляем src/
    в sys.path чтобы import сработал даже без colcon-сборки.
    """
    if str(SRC_ROOT) not in sys.path:
        sys.path.insert(0, str(SRC_ROOT))
    return importlib.import_module(FACTORY_MODULE)


def test_factory_module_imports():
    """factory живёт в rob_box_perception (Python-пакет), не в launch/."""
    factory = _load_factory()
    assert hasattr(factory, 'make_hailo_node_launch'), (
        'launch_factory.make_hailo_node_launch не найден '
        '(issue #2658 Acceptance #2).'
    )


def _declared_arg_names(launch_description) -> List[str]:
    """Извлечь имена DeclareLaunchArgument из LaunchDescription."""
    from launch.actions import DeclareLaunchArgument

    names: List[str] = []
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            names.append(entity.name)
    return names


def test_make_hailo_node_launch_face_includes_nms_no_legacy_input():
    """vision_face: nms_iou_threshold есть, input_topic — нет."""
    factory = _load_factory()
    ld = factory.make_hailo_node_launch(
        executable='vision_face',
        confidence_threshold_default='0.6',
        include_nms_iou=True,
        include_input_topic=False,
        preflight_prefix='vision_face',
    )
    assert isinstance(ld, launch.LaunchDescription)
    names = _declared_arg_names(ld)
    assert 'nms_iou_threshold' in names, (
        'vision_face должен объявлять nms_iou_threshold.'
    )
    assert 'input_topic' not in names, (
        'vision_face НЕ должен объявлять legacy input_topic.'
    )
    assert 'confidence_threshold' in names


def test_make_hailo_node_launch_hailo_includes_legacy_input_no_nms():
    """vision_hailo: input_topic есть (back-compat), nms — нет."""
    factory = _load_factory()
    ld = factory.make_hailo_node_launch(
        executable='vision_hailo',
        confidence_threshold_default='0.5',
        include_nms_iou=False,
        include_input_topic=True,
        preflight_prefix='vision_hailo',
    )
    assert isinstance(ld, launch.LaunchDescription)
    names = _declared_arg_names(ld)
    assert 'input_topic' in names, (
        'vision_hailo должен сохранять legacy input_topic (ADR-0104).'
    )
    assert 'nms_iou_threshold' not in names, (
        'vision_hailo НЕ должен объявлять nms_iou_threshold (yolo, '
        'NMS внутри HEF).'
    )


def test_make_hailo_node_launch_default_confidence_override():
    """confidence_threshold_default пробрасывается в DeclareLaunchArgument."""
    factory = _load_factory()
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions

    ld = factory.make_hailo_node_launch(
        executable='vision_face',
        confidence_threshold_default='0.42',
        include_nms_iou=True,
        preflight_prefix='vision_face',
    )
    args_by_name = {
        e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)
    }
    # Humble: ``DeclareLaunchArgument.default_value`` — список
    # Substitution'ов, а не строка; раскрываем его в пустом контексте.
    default = perform_substitutions(
        LaunchContext(), args_by_name['confidence_threshold'].default_value
    )
    assert default == '0.42', (
        'default_value confidence_threshold должен быть '
        'confidence_threshold_default (0.42), не hardcoded.'
    )


def test_make_hailo_node_launch_node_executable_and_name_match():
    """Node(executable=name) и Node(name=name) — один executable-параметр."""
    factory = _load_factory()
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node

    ld = factory.make_hailo_node_launch(
        executable='vision_hailo',
        confidence_threshold_default='0.5',
        include_nms_iou=False,
        include_input_topic=True,
        preflight_prefix='vision_hailo',
    )
    nodes = [e for e in ld.entities if isinstance(e, Node)]
    assert len(nodes) == 1
    node = nodes[0]
    # launch_ros 0.19 (Humble) не даёт публичных ``executable``/``name``/
    # ``package``/``parameters``: пакет и executable — ``node_package`` /
    # ``node_executable``, ``node_name`` бросает RuntimeError до execute(),
    # поэтому имя и параметры читаем из name-mangled полей конструктора,
    # а ``output`` — список Substitution'ов.
    assert node.node_executable == 'vision_hailo'
    assert node._Node__node_name == 'vision_hailo'
    assert node.node_package == 'rob_box_perception'
    assert perform_substitutions(LaunchContext(), node.output) == 'screen'
    assert len(node._Node__parameters) == 1


def test_vision_face_launch_smoke_returns_launch_description():
    """vision_face.launch.py → generate_launch_description() OK."""
    mod = _load_vision_face_launch()
    ld = mod.generate_launch_description()
    assert isinstance(ld, launch.LaunchDescription)
    names = _declared_arg_names(ld)
    assert 'confidence_threshold' in names
    assert 'nms_iou_threshold' in names
    assert 'input_topic' not in names


def test_vision_hailo_launch_smoke_returns_launch_description():
    """vision_hailo.launch.py → generate_launch_description() OK."""
    mod = _load_vision_hailo_launch()
    ld = mod.generate_launch_description()
    assert isinstance(ld, launch.LaunchDescription)
    names = _declared_arg_names(ld)
    assert 'confidence_threshold' in names
    assert 'input_topic' in names
    assert 'nms_iou_threshold' not in names


def _process_exited(node):
    """Событие «процесс узла завершился» для обработчиков launch (без запуска процесса)."""
    from launch.events.process import ProcessExited

    return ProcessExited(
        action=node,
        name=f'{node.node_executable}-1',
        cmd=[node.node_executable],
        cwd=None,
        env=None,
        pid=1,
        returncode=1,
    )


def test_vision_face_launch_shuts_down_when_face_node_exits():
    """Смерть vision_face гасит весь launch, падение observe_node — нет (#6302, испытание 20.12.2026).

    observe_node (#6158) живёт в том же launch. Без обработчика launch переживал узел лиц: после
    fail-fast «камера не дала кадр за 10 с» контейнер не выходил, ``restart: unless-stopped`` не
    срабатывал, vision-face висел unhealthy без лиц до ручного перезапуска.
    """
    from launch import LaunchContext
    from launch.actions import RegisterEventHandler, Shutdown
    from launch_ros.actions import Node

    ld = _load_vision_face_launch().generate_launch_description()
    nodes = {entity.node_executable: entity for entity in ld.entities if isinstance(entity, Node)}
    assert set(nodes) == {'vision_face', 'observe_node'}
    handlers = [entity.event_handler for entity in ld.entities if isinstance(entity, RegisterEventHandler)]

    face_exit = _process_exited(nodes['vision_face'])
    matching = [handler for handler in handlers if handler.matches(face_exit)]
    assert len(matching) == 1, 'на выход vision_face должен отвечать ровно один обработчик'
    actions = matching[0].handle(face_exit, LaunchContext())
    assert any(isinstance(action, Shutdown) for action in actions), (
        'выход vision_face обязан гасить launch (Shutdown) — иначе контейнер не перезапустится'
    )

    observe_exit = _process_exited(nodes['observe_node'])
    assert not any(handler.matches(observe_exit) for handler in handlers), (
        'падение observe_node не должно гасить узел лиц'
    )


def test_vision_hailo_launch_starts_the_pose_node_only_when_asked():
    """Поза (#7602) — второй процесс рядом с узлом предметов; ``pose_enabled=false`` — его нет."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node

    ld = _load_vision_hailo_launch().generate_launch_description()
    defaults = {e.name: e.default_value for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert perform_substitutions(LaunchContext(), defaults['pose_enabled']) == 'false'
    assert 'pose_hef_path' in defaults

    nodes = {entity.node_executable: entity for entity in ld.entities if isinstance(entity, Node)}
    assert set(nodes) == {'vision_hailo', 'pose_node'}
    assert nodes['vision_hailo'].condition is None
    for word, started in (('true', True), ('false', False)):
        context = LaunchContext()
        context.launch_configurations['pose_enabled'] = word
        assert nodes['pose_node'].condition.evaluate(context) is started


def test_vision_hailo_launch_takes_the_person_look_model_and_it_is_off_by_default():
    """Вид людей (#7610) считает сам узел предметов: путь к модели — его параметр, пусто — выключено."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node

    ld = _load_vision_hailo_launch().generate_launch_description()
    defaults = {e.name: e.default_value for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert perform_substitutions(LaunchContext(), defaults['person_look_hef_path']) == ''
    (main_node,) = [e for e in ld.entities if isinstance(e, Node) and e.node_executable == 'vision_hailo']
    given = {perform_substitutions(LaunchContext(), name) for name in main_node._Node__parameters[0]}
    assert 'person_look_hef_path' in given


def test_pose_node_does_not_keep_the_container_without_vision_hailo():
    """Как у лиц и ``observe_node`` (#6302): умер главный узел — launch гаснет, умерла поза — нет."""
    from launch import LaunchContext
    from launch.actions import RegisterEventHandler, Shutdown
    from launch_ros.actions import Node

    ld = _load_vision_hailo_launch().generate_launch_description()
    nodes = {entity.node_executable: entity for entity in ld.entities if isinstance(entity, Node)}
    handlers = [entity.event_handler for entity in ld.entities if isinstance(entity, RegisterEventHandler)]

    main_exit = _process_exited(nodes['vision_hailo'])
    (handler,) = [one for one in handlers if one.matches(main_exit)]
    assert any(isinstance(action, Shutdown) for action in handler.handle(main_exit, LaunchContext()))
    assert not any(one.matches(_process_exited(nodes['pose_node'])) for one in handlers)
