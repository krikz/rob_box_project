from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


def load_module():
    module_path = Path(__file__).resolve().parents[2] / "docker/main/scripts/rtabmap/patch_rtabmap_launch.py"
    spec = spec_from_file_location("patch_rtabmap_launch", module_path)
    module = module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_patch_injects_required_rtabmap_params_without_map_reanchoring(tmp_path):
    module = load_module()
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(
        "Node(parameters=[{\n" '    "Mem/IncrementalMemory": LaunchConfiguration("Mem/IncrementalMemory"),\n' "}])\n",
        encoding="utf-8",
    )

    module.LAUNCH_FILE = str(launch_file)

    assert module.patch() is True

    patched = launch_file.read_text(encoding="utf-8")
    assert '"Grid/Sensor": "0"' in patched
    assert '"Optimizer/Strategy": "1"' in patched
    assert '"RGBD/OptimizeFromGraphEnd": "true"' not in patched
    # #4495: Mem/IncrementalMemory ставит сам launch из localization:= (дубль ключа в dict был мёртвым),
    # Odom/* узел rtabmap стирает (CoreWrapper) — в его dict их нет.
    assert '"Mem/IncrementalMemory": "false"' not in patched
    assert '"Odom/ResetCountdown"' not in patched


def test_patch_migrates_legacy_tag_detections_remap(tmp_path):
    """Issue #670: rtabmap warns that \"tag_detections\" is deprecated.

    Patch must remap the CURRENT internal subscription
    (\"apriltag/detections\") instead of the legacy one (\"tag_detections\"),
    so the data flows through the non-deprecated subscription and the warning
    disappears.
    """
    module = load_module()
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(
        "Node(\n"
        "    remappings=[\n"
        "        (\"tag_detections\", LaunchConfiguration('tag_topic')),\n"
        "        (\"scan\", LaunchConfiguration('scan_topic')),\n"
        "    ],\n"
        "    parameters=[{\n"
        '    "Mem/IncrementalMemory": LaunchConfiguration("Mem/IncrementalMemory"),\n'
        "    }])\n",
        encoding="utf-8",
    )

    module.LAUNCH_FILE = str(launch_file)

    assert module.patch() is True

    patched = launch_file.read_text(encoding="utf-8")
    # Legacy remap replaced with the current internal name.
    assert "(\"apriltag/detections\", LaunchConfiguration('tag_topic'))" in patched
    assert '("tag_detections",' not in patched
    # Other remappings must be preserved.
    assert "(\"scan\", LaunchConfiguration('scan_topic'))" in patched


def test_patch_remap_is_idempotent(tmp_path):
    """Re-running the patch on an already-migrated launch must be a no-op
    (returns True and does not duplicate the remap line)."""
    module = load_module()
    launch_file = tmp_path / "rtabmap.launch.py"
    already = (
        "Node(\n"
        "    remappings=[\n"
        "        (\"apriltag/detections\", LaunchConfiguration('tag_topic')),\n"
        "    ],\n"
        "    parameters=[{\n"
        '        "Grid/Sensor": "0",\n'
        '    "Mem/IncrementalMemory": LaunchConfiguration("Mem/IncrementalMemory"),\n'
        "    }])\n"
    )
    launch_file.write_text(already, encoding="utf-8")

    module.LAUNCH_FILE = str(launch_file)

    assert module.patch() is True
    # No duplicates of the migrated remap.
    patched = launch_file.read_text(encoding="utf-8")
    assert patched.count('("apriltag/detections",') == 1


_ICP_AND_RTABMAP_NODES = (
    "Node(\n"
    "    package='rtabmap_odom', executable='icp_odometry', name=\"icp_odometry\",\n"
    "    parameters=[{\n"
    "        \"frame_id\": LaunchConfiguration('frame_id'),\n"
    "    }]),\n"
    "Node(\n"
    "    package='rtabmap_slam', executable='rtabmap', name=\"rtabmap\",\n"
    "    parameters=[{\n"
    '    "Mem/IncrementalMemory": LaunchConfiguration("Mem/IncrementalMemory"),\n'
    "    }])\n"
)


def _icp_block(text):
    start = text.index("executable='icp_odometry'")
    return text[start : text.index("Node(", start)]


def test_patch_sets_icp_odometry_reset_countdown_explicitly(tmp_path):
    """#4495: явный параметр узла icp_odometry (rtabmap.ini не применялся: HIL 06.11, ros2 param get = 0).

    Без сброса одометрия после одной неудачной регистрации осталась lost на весь прогон (8309 кадров
    из 8946) и стек ехал на колёсах. Параметр должен стоять явным параметром узла icp_odometry.
    """
    module = load_module()
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    module.LAUNCH_FILE = str(launch_file)

    assert module.patch() is True

    patched = launch_file.read_text(encoding="utf-8")
    assert '"Odom/ResetCountdown": "1"' in _icp_block(patched)
    # Patch 1 по-прежнему в узле rtabmap
    assert '"Grid/Sensor": "0"' in patched[patched.index("executable='rtabmap'") :]


def test_icp_patch_is_idempotent(tmp_path):
    module = load_module()
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    module.LAUNCH_FILE = str(launch_file)

    assert module.patch() is True
    once = launch_file.read_text(encoding="utf-8")
    assert module.patch() is True
    assert launch_file.read_text(encoding="utf-8") == once
    assert _icp_block(once).count('"Odom/ResetCountdown"') == 1


def test_icp_odometry_deskewing_is_enabled_as_bool(tmp_path):
    """#4617: humble icp_odometry defaults deskewing to false and the stock launch does not set it.

    The flag must land in the icp_odometry Node dict as a bool. A quoted string is a type
    mismatch, and the node would keep false. Odom/Deskewing is the core default and is not
    this flag. deskewing_slerp stays off (node default).
    """
    module = load_module()
    assert module.ICP_ODOMETRY_PARAMS["deskewing"] is True
    assert "deskewing_slerp" not in module.ICP_ODOMETRY_PARAMS
    assert "Odom/Deskewing" not in module.ICP_ODOMETRY_PARAMS
    assert "deskewing" not in module.RTABMAP_PARAMS

    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    module.LAUNCH_FILE = str(launch_file)
    assert module.patch() is True

    icp = _icp_block(launch_file.read_text(encoding="utf-8"))
    assert '"deskewing": True' in icp
    assert '"deskewing": "true"' not in icp
    assert '"deskewing": "True"' not in icp



def test_corridor_thresholds_only_with_the_patched_core(tmp_path):
    """#6302: Icp/PointToPlaneMinComplexity 0.20 — только вместе с порогом первого кадра OdomF2M/ScanInitMinComplexity
    (правка ядра 0001). Ядро без правки — ни того, ни другого: один порог 0.20 запер бы одометрию в коридоре."""
    module = load_module()
    assert module.ICP_CORRIDOR_PARAMS == {
        "Icp/PointToPlaneMinComplexity": "0.20",
        "OdomF2M/ScanInitMinComplexity": "0.02",
    }
    launch_file = tmp_path / "rtabmap.launch.py"
    module.LAUNCH_FILE = str(launch_file)

    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    assert module.patch(core_has_gate=True) is True
    patched = launch_file.read_text(encoding="utf-8")
    icp, rtabmap = _icp_block(patched), patched[patched.index("executable='rtabmap'") :]
    for key, value in module.ICP_CORRIDOR_PARAMS.items():
        assert f'"{key}": "{value}"' in icp and f'"{key}"' not in rtabmap, key
    assert '"Odom/ResetCountdown": "1"' in icp and '"deskewing": True' in icp

    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    assert module.patch(core_has_gate=False) is True
    icp = _icp_block(launch_file.read_text(encoding="utf-8"))
    for key in module.ICP_CORRIDOR_PARAMS:
        assert f'"{key}"' not in icp, key
    assert '"Odom/ResetCountdown": "1"' in icp


def test_patched_core_is_recognised_by_its_parameter_key(tmp_path):
    """Правку ядра видно по ключу параметра в librtabmap_core: макрос RTABMAP_PARAM кладёт строку ключа в библиотеку."""
    module = load_module()
    plain = tmp_path / "plain" / "librtabmap_core.so.0.25.2"
    patched = tmp_path / "patched" / "librtabmap_core.so.0.25.2"
    plain.parent.mkdir()
    patched.parent.mkdir()
    plain.write_bytes(b"\x7fELF ... Icp/PointToPlaneMinComplexity ... OdomF2M/ScanRange ...")
    patched.write_bytes(b"\x7fELF ... OdomF2M/ScanRange ... OdomF2M/ScanInitMinComplexity ...")
    assert module.core_has_scan_init_gate((str(plain.parent / "librtabmap_core.so.*"),)) is False
    assert module.core_has_scan_init_gate((str(patched.parent / "librtabmap_core.so.*"),)) is True
    assert module.core_has_scan_init_gate((str(tmp_path / "missing" / "librtabmap_core.so.*"),)) is False
    # Пути установки: база робота (/usr/local, introlab) и apt (сим).
    assert "/usr/local/lib/librtabmap_core.so.*" in module.CORE_LIBRARY_GLOBS
    assert any(pattern.startswith("/opt/ros/") for pattern in module.CORE_LIBRARY_GLOBS)

def test_icp_patch_skips_launch_without_icp_node():
    module = load_module()
    content = 'Node(parameters=[{\n    "Mem/IncrementalMemory": LaunchConfiguration("Mem/IncrementalMemory"),\n}])\n'
    patched, changed = module.patch_icp_odometry(content)
    assert changed is False and patched == content


def test_rendered_params_match_the_dicts(tmp_path):
    """Что в dict модуля, то и в launch: каждая пара ключ–значение ровно в своём узле."""
    module = load_module()
    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    module.LAUNCH_FILE = str(launch_file)

    assert module.patch() is True

    patched = launch_file.read_text(encoding="utf-8")
    icp, rtabmap = _icp_block(patched), patched[patched.index("executable='rtabmap'") :]
    for key, value in module.RTABMAP_PARAMS.items():
        literal = module.render_param_value(value)
        assert f'"{key}": {literal}' in rtabmap and f'"{key}"' not in icp, key
    for key, value in module.ICP_ODOMETRY_PARAMS.items():
        literal = module.render_param_value(value)
        assert f'"{key}": {literal}' in icp and f'"{key}"' not in rtabmap, key


# #5161: эти ключи не ставим. Optimizer/Strategy=1 и GravitySigma=0 - решение HIL
# (docs/research/2026-11-05-nav2-hil-tuning.md §9.6): без замера не менять.
# RGBD/ProximityBySpace=false в том же замере дал 0 proximity-связей. DetectionRate,
# NeighborLinkRefining, OptimizeFromGraphEnd апстрим не ставит, и молчаливый ретюнинг
# «чтобы заткнуть has hessian not valid» тест должен поймать.
_NOT_OURS = (
    "RGBD/ProximityBySpace",
    "Rtabmap/DetectionRate",
    "RGBD/NeighborLinkRefining",
    "RGBD/OptimizeFromGraphEnd",
)

# #5307: шаг узлов задан явно, но только умолчанием апстрима. Узел на старте берёт из базы карты каждый
# параметр, которого нет в запуске (стенд HIL 10.12.2026: боевой запуск на карте, снятой с шагом 0.3, -
# `ros2 param get /rtabmap/rtabmap RGBD/LinearUpdate` ответил 0.3). Явное значение от карты не зависит.
# Ретюнинг шага (#5161) тест ловит как раньше: любое значение, кроме умолчания, - красный.
_PINNED_TO_UPSTREAM_DEFAULT = {
    "RGBD/LinearUpdate": "0.1",
    "RGBD/AngularUpdate": "0.1",
}


def test_dropped_frames_are_not_written_to_the_database(tmp_path):
    """#5462: кадр, который узел отбросил, в базу карты не пишется.

    В съёмке кадр до порога сдвига в граф не идёт, но с умолчанием rtabmap (Mem/NotLinkedNodesKept=true)
    ложился в базу строкой Node с весом -9, со сканом и сеткой: живой робот 11.12.2026, 380 с стоянки -
    347 таких строк при 2 узлах графа, 0.93 МБ в минуту. Параметр стоит явным параметром узла rtabmap,
    значит от базы не зависит (узел берёт из базы только то, чего нет в запуске).
    """
    module = load_module()
    assert module.RTABMAP_PARAMS["Mem/NotLinkedNodesKept"] == "false"
    assert "Mem/NotLinkedNodesKept" not in module.ICP_ODOMETRY_PARAMS

    launch_file = tmp_path / "rtabmap.launch.py"
    launch_file.write_text(_ICP_AND_RTABMAP_NODES, encoding="utf-8")
    module.LAUNCH_FILE = str(launch_file)
    assert module.patch() is True

    patched = launch_file.read_text(encoding="utf-8")
    rtabmap_node = patched[patched.index("executable='rtabmap'") :]
    assert rtabmap_node.count('"Mem/NotLinkedNodesKept": "false",') == 1
    assert '"Mem/NotLinkedNodesKept"' not in _icp_block(patched)
    # Launch сам ставит Mem/IncrementalMemory после наших параметров: порядок прежний.
    assert rtabmap_node.index('"Mem/NotLinkedNodesKept"') < rtabmap_node.index('"Mem/IncrementalMemory"')


def test_measured_optimizer_params_are_locked_and_not_duplicated():
    """#5161: Strategy=1, GravitySigma=0, Force3DoF=true - ровно один раз, в узле rtabmap.

    Compose этих ключей не держит (docker/main/docker-compose.yaml, комментарий у сервиса
    rtabmap: параметры живут только здесь). Дубль ключа в launch - мёртвый параметр.
    """
    module = load_module()
    locked = {
        "Optimizer/Strategy": "1",
        "Optimizer/GravitySigma": "0",
        "Reg/Force3DoF": "true",
    }
    for key, value in locked.items():
        assert module.RTABMAP_PARAMS[key] == value
        assert key not in module.ICP_ODOMETRY_PARAMS

    for key in _NOT_OURS:
        assert key not in module.RTABMAP_PARAMS, key
        assert key not in module.ICP_ODOMETRY_PARAMS, key

    for key, upstream_default in _PINNED_TO_UPSTREAM_DEFAULT.items():
        assert module.RTABMAP_PARAMS[key] == upstream_default, key
        assert key not in module.ICP_ODOMETRY_PARAMS, key

    keys = list(module.RTABMAP_PARAMS)
    assert len(keys) == len(set(keys))


def test_proximity_max_paths_is_the_measured_value():
    """#5307: один путь близости на обновление — значение замера, а не умолчание rtabmap (3).

    Стенд HIL 16.12.2026, Depot, съёмка двумя проходами по 13 целей, второй — по уже снятому (512 → 1019 узлов):
    обновление rtabmap 172 мс (медиана) против 1067 мс с умолчанием, промахи такта контроллера 6.9 % против 19.6 %,
    ошибка оценки против истины та же (docs/research/2026-12-09-nav-operating-envelope.md §3.2). Ключ стоит явным
    параметром узла rtabmap, иначе узел возьмёт значение из базы карты. Вернуть 3 — только с новым замером.
    """
    module = load_module()
    assert module.RTABMAP_PARAMS["RGBD/ProximityMaxPaths"] == "1"
    assert "RGBD/ProximityMaxPaths" not in module.ICP_ODOMETRY_PARAMS
