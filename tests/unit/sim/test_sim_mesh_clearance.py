"""rob_box_sim.mesh_clearance: зазор корпуса до мешей модели вдоль трека (#4560)."""

from __future__ import annotations

import json
import math

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("PIL")

from rob_box_sim.geometry2d import ROBOT_FOOTPRINT  # noqa: E402

from rob_box_sim import mesh_clearance as mc  # noqa: E402

CM = 0.011  # точность растра: клетка 1 см
IDENTITY = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"
FACES = ((0, 1, 3), (0, 3, 2), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4))
FACES += ((1, 3, 7), (1, 7, 5))


def _box(x0, x1, y0, y1, z0, z1):
    return [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], FACES


def _node(name, points, faces, matrix=IDENTITY, extra=""):
    """Узел сцены и его меш: координаты в сантиметрах, как в файлах Depot, индексы с шагом 2 (вершина, нормаль)."""
    xyz = " ".join(f"{v * 100:.4f}" for p in points for v in p)
    index = " ".join(f"{k} 0" for face in faces for k in face)
    geometry = (
        f'<geometry id="{name}-lib"><mesh><source id="{name}-pos"><float_array id="{name}-a">{xyz}</float_array>'
        f'<technique_common><accessor stride="3"/></technique_common></source>'
        f'<vertices id="{name}-vtx"><input semantic="POSITION" source="#{name}-pos"/></vertices>'
        f'<triangles count="{len(faces)}"><input semantic="VERTEX" offset="0" source="#{name}-vtx"/>'
        f'<input semantic="NORMAL" offset="1" source="#{name}-n"/><p>{index}</p></triangles></mesh></geometry>'
    )
    node = f'<node name="{name}"><matrix>{matrix}</matrix>{extra}<instance_geometry url="#{name}-lib"/></node>'
    return geometry, node


def _model(folder, parts, up="Z_UP", scale=1.0, matrix=IDENTITY, extra="", link_extra=""):
    """Папка модели: ``parts`` — имя → (вершины, грани); каждая часть — свой visual с submesh."""
    nodes = [_node(name, *mesh, matrix=matrix, extra=extra) for name, mesh in parts.items()]
    folder.mkdir(exist_ok=True)
    (folder / "world.dae").write_text(
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">'
        f'<asset><unit meter="0.01"/><up_axis>{up}</up_axis></asset>'
        f"<library_geometries>{''.join(g for g, _ in nodes)}</library_geometries>"
        f"<library_visual_scenes><visual_scene>{''.join(n for _, n in nodes)}</visual_scene></library_visual_scenes>"
        "</COLLADA>",
        encoding="utf-8",
    )
    visuals = "".join(
        f'<visual name="{name}_visual"><geometry><mesh><scale>{scale} {scale} {scale}</scale><uri>world.dae</uri>'
        f"<submesh><name>{name}</name><center>false</center></submesh></mesh></geometry></visual>"
        for name in parts
    )
    (folder / "model.sdf").write_text(
        f'<sdf version="1.6"><model name="m"><link name="l">{link_extra}{visuals}</link></model></sdf>',
        encoding="utf-8",
    )
    return folder


def _report(folder, track, pose=(0.0, 0.0, 0.0)):
    return mc.report(mc.body_layer(mc.load_model(folder), pose, track), track)


STAND = [(0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)]
WALL = _box(1.0, 1.1, -2, 2, 0, 3)


def test_gap_to_wall_ahead_and_after_turn(tmp_path):
    folder = _model(tmp_path / "m", {"WALL": WALL})
    near = _report(folder, STAND)["closest"]
    assert near["gap_m"] == pytest.approx(1.0 - ROBOT_FOOTPRINT.x_max, abs=CM)
    assert (near["part"], near["blind"]) == ("WALL", False)
    side = _report(folder, [(0.0, 0.0, 0.0, math.pi / 2)])["closest"]
    assert side["gap_m"] == pytest.approx(1.0 - ROBOT_FOOTPRINT.y_max, abs=CM)


def test_pallet_wider_than_its_load_is_blind_and_touched(tmp_path):
    """Depot 22.12: ящик лидар видит, край поддона под ним — нет; корпус заехал на край и отъехал."""
    parts = {"LOAD": _box(1.0, 1.6, -0.5, 0.5, 0.2, 1.2), "PALLET": _box(0.6, 1.8, -0.5, 0.5, 0.06, 0.2)}
    drive = [(float(t), x, 0.0, 0.0) for t, x in enumerate((0.0, 0.2, 0.35, 0.4, 0.35, 0.2, 0.0))]
    rep = _report(_model(tmp_path / "m", parts), drive)
    assert rep["closest"] == rep["closest_blind"]
    (touch,) = rep["contacts"]
    assert (touch["part"], touch["blind"], touch["sim"]) == ("PALLET", True, 3.0)
    assert touch["gap_m"] == pytest.approx(0.6 - 0.4 - ROBOT_FOOTPRINT.x_max, abs=CM)
    assert (touch["from_sim"], touch["dur_s"]) == (2.0, 2.0)
    assert rep["parts"]["LOAD"] == pytest.approx(1.0 - 0.4 - ROBOT_FOOTPRINT.x_max, abs=CM)


def test_low_edge_close_to_what_lidar_sees_is_not_blind(tmp_path):
    """Выступ в пределах NEAR_M от видимого Nav2 обходит вместе с ним."""
    parts = {"LOAD": _box(1.0, 1.6, -0.5, 0.5, 0.2, 1.2), "PALLET": _box(0.95, 1.65, -0.5, 0.5, 0.06, 0.2)}
    rep = _report(_model(tmp_path / "m", parts), STAND)
    assert (rep["closest"]["part"], rep["closest"]["blind"]) == ("PALLET", False)


def test_only_body_heights_count(tmp_path):
    """Порог ниже корпуса и полка выше него не мешают, даже если робот стоит прямо в них."""
    parts = {"SILL": _box(-1, 1, -1, 1, 0, 0.07), "SHELF": _box(-1, 1, -1, 1, 0.65, 0.7)}
    rep = _report(_model(tmp_path / "m", parts), STAND)
    assert rep["closest"] is None and rep["closest_blind"] is None
    assert rep["contacts"] == [] and rep["parts"] == {}


def test_slope_is_cut_at_body_bottom(tmp_path):
    """Наклонная грань от пола у x = 1 до метра у x = 2: корпус задевает её там, где она выше 0.080 м."""
    ramp = ([(1, -1, 0), (1, 1, 0), (2, 1, 1), (2, -1, 1)], ((0, 1, 2), (0, 2, 3)))
    near = _report(_model(tmp_path / "m", {"RAMP": ramp}), STAND)["closest"]
    assert near["gap_m"] == pytest.approx(1.080 - ROBOT_FOOTPRINT.x_max, abs=CM)


def test_scale_node_matrix_and_model_pose(tmp_path):
    """Стена в узле, сдвинутом на 1 м по x, модель вдвое меньше и повёрнута в мире на 90°."""
    shifted = "1 0 0 100 0 1 0 0 0 0 1 0 0 0 0 1"
    folder = _model(tmp_path / "m", {"WALL": WALL}, scale=0.5, matrix=shifted)
    near = _report(folder, STAND, pose=(0.0, -0.2, math.pi / 2))["closest"]  # грань x = 2 → y = 0.5 · 2 − 0.2
    assert near["gap_m"] == pytest.approx(0.8 - ROBOT_FOOTPRINT.y_max, abs=CM)
    assert near["at"][1] == pytest.approx(0.8, abs=2 * CM)


def test_long_track_is_measured_by_windows_without_losing_anything(tmp_path, monkeypatch):
    """Клетки берутся только вокруг окна поз: те же зазоры, что по всему слою сразу, и на стыках окон тоже."""
    posts = {f"POST{k}": _box(k, k + 0.1, 0.5 + 0.1 * k, 0.7 + 0.1 * k, 0, 1) for k in range(8)}
    layer_args = mc.load_model(_model(tmp_path / "m", posts)), (0.0, 0.0, 0.0)
    drive = [(0.1 * k, 0.05 * k, 0.0, 0.3 * math.sin(0.2 * k)) for k in range(150)]
    layer = mc.body_layer(*layer_args, drive)
    whole = mc.gaps(layer, drive)
    monkeypatch.setattr(mc, "WINDOW_POSES", 7)
    sizes = []
    to_body = mc._to_body
    monkeypatch.setattr(mc, "_to_body", lambda near, pose: sizes.append(near.x.size) or to_body(near, pose))
    np.testing.assert_array_equal(mc.gaps(layer, drive), whole)
    assert np.isfinite(whole).any() and np.isinf(whole).any()
    assert sum(sizes) < len(drive) * layer.x.size / 2


def test_far_objects_are_not_measured(tmp_path):
    folder = _model(tmp_path / "m", {"WALL": _box(5, 6, -1, 1, 0, 2)})
    rep = _report(folder, STAND)
    assert rep["closest"] is None and rep["parts"] == {}


@pytest.mark.parametrize(
    ("broken", "message"),
    [
        ({"up": "Y_UP"}, "up_axis=Y_UP"),
        ({"extra": "<rotate>0 0 1 90</rotate>"}, "rotate"),
        ({"link_extra": "<pose>1 0 0 0 0 0</pose>"}, "pose"),
        ({"link_extra": '<visual name="v"><geometry><box/></geometry></visual>'}, "visual v"),
    ],
)
def test_unsupported_files_are_errors_not_silent_gaps(tmp_path, broken, message):
    with pytest.raises(ValueError, match=message):
        mc.load_model(_model(tmp_path / "m", {"WALL": WALL}, **broken))


def test_cli_writes_line_and_json(tmp_path, capsys):
    folder = _model(tmp_path / "m", {"WALL": WALL, "PALLET": _box(-0.6, -0.4, -0.5, 0.5, 0.06, 0.2)})
    log = tmp_path / "coverage.log"
    log.write_text("PLAN poses=1\n10:00 TRACK sim=5.00 x=0.000 y=0.000 yaw=0.0\n", encoding="utf-8")
    assert mc.main([str(folder), str(log), "--out", str(tmp_path / "c.json")]) == 0
    line = capsys.readouterr().out.strip()
    assert line.startswith("CLEARANCE min_m=0.") and " part=PALLET " in line and " sim=5.0 " in line
    assert " blind_part=PALLET " in line and line.endswith("contacts=0 contact_s=0.0 poses=1")
    rep = json.loads((tmp_path / "c.json").read_text(encoding="utf-8"))
    assert set(rep["parts"]) == {"WALL", "PALLET"}


def test_cli_says_when_nothing_is_near(tmp_path, capsys):
    folder = _model(tmp_path / "m", {"WALL": _box(5, 6, -1, 1, 0, 2)})
    log = tmp_path / "coverage.log"
    log.write_text("TRACK sim=5.00 x=0.000 y=0.000 yaw=0.0\n", encoding="utf-8")
    assert mc.main([str(folder), str(log)]) == 0
    assert "CLEARANCE min_m=>1.0 blind_min_m=>1.0 contacts=0" in capsys.readouterr().out


def test_cli_without_track_is_an_error(tmp_path, capsys):
    log = tmp_path / "empty.log"
    log.write_text("GOAL_START p0000\n", encoding="utf-8")
    assert mc.main([str(tmp_path), str(log)]) == 2
    assert "TRACK" in capsys.readouterr().err
