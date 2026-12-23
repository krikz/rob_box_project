"""Прогон обхода → файл проезда для ролика канала (#6310): поля, числа как в COVERAGE_DONE, модель робота. Без ROS."""

import json

import numpy as np
import pytest
from rob_box_sim import coverage_ride as cr
from rob_box_sim.coverage_metric import coverage_result, covered_mask
from rob_box_sim.coverage_plan import coverage_space, load_grid_npz, save_grid_npz
from rob_box_sim.geometry2d import ROBOT_FOOTPRINT
from rob_box_sim.map_check import OccupancyGrid

RES = 0.05
#: Проезд 2.4 м по полосе y=1.5 слева направо, 0.12 м/с.
TRACK = [(100.0 + 0.2 * i, 1.0 + 0.024 * i, 1.5, 0.0) for i in range(101)]


def hall_grid(w=100, h=80):
    """Зал 5 × 4 м: стены по краю, справа щель 0.6 м, куда корпус не пролезет, верхний ряд лидар не видел."""
    a = np.zeros((h, w), dtype=np.int16)
    a[0, :] = a[-2, :] = a[:, 0] = a[:, -1] = 100
    a[1:60, 86] = 100
    a[-1, :] = -1
    return OccupancyGrid(w, h, RES, -0.5, 0.0, a.reshape(-1).tolist())


@pytest.fixture
def run_dir(tmp_path):
    run = tmp_path / "20261222_1808"
    (run / "coverage").mkdir(parents=True)
    save_grid_npz(hall_grid(), run / "coverage" / "plan_map.npz")
    (run / "coverage" / "track.json").write_text(json.dumps(TRACK), encoding="utf-8")
    return run


def touch(run, *blind):
    contacts = [{"sim": 105.0 + i, "at": [2.0 + i, 1.8], "blind": flag} for i, flag in enumerate(blind)]
    (run / "clearance.json").write_text(json.dumps({"contacts": contacts}), encoding="utf-8")


def test_the_numbers_are_those_of_the_run(run_dir):
    """Процент в ролике — тот же, что печатает COVERAGE_DONE: одна метрика, один знаменатель."""
    fields, meta = cr.ride_fields(run_dir, "Обход зала")
    space = coverage_space(load_grid_npz(run_dir / "coverage" / "plan_map.npz"), TRACK[0][1:3])
    expected = coverage_result(space, covered_mask(space, TRACK))
    assert expected.covered_m2 > 1.0
    assert meta["percent"] == expected.pct != expected.free_pct
    assert np.array_equal(fields["floor"], space.coverable)
    assert fields["floor"].sum() < (fields["grid"] == 0).sum(), "щель — не пол, от которого считают процент"
    assert meta["meters"] == pytest.approx(2.4)
    assert meta["title"] == "Обход зала" and meta["simulated"] is True


def test_the_map_the_track_and_the_hull_go_as_they_are(run_dir):
    fields, meta = cr.ride_fields(run_dir, "Обход зала")
    grid = fields["grid"]
    assert grid.shape == (80, 100) and grid.dtype == np.int8
    assert (grid[-1] == -1).all() and (grid[-2] == 1).all() and (grid[1:60, 86] == 1).all()
    assert (grid[1:-2, 1:86] == 0).all()
    assert float(fields["cell_m"]) == RES and fields["origin"].tolist() == [-0.5, 0.0]
    assert np.allclose(fields["track"], TRACK)
    hull = ROBOT_FOOTPRINT
    assert fields["hull"].tolist() == [hull.x_min, hull.x_max, hull.y_min, hull.y_max]
    assert meta["place"] == "5 × 4 м, едет сам"


def test_touches_are_marked_and_explained_only_when_the_lidar_missed_them_all(run_dir):
    fields, meta = cr.ride_fields(run_dir, "")
    assert fields["marks"].shape == (0, 3) and meta["marks"]["note"] == ""
    touch(run_dir, True, True)
    fields, meta = cr.ride_fields(run_dir, "")
    assert fields["marks"].tolist() == [[105.0, 2.0, 1.8], [106.0, 3.0, 1.8]]
    assert meta["marks"]["note"] == "низкие ящики лидар не видит"
    touch(run_dir, True, False)
    assert cr.ride_fields(run_dir, "")[1]["marks"]["note"] == "", "одно касание лидар видел: причину не выдумываем"


def test_a_run_without_a_ride_is_an_error(run_dir):
    (run_dir / "coverage" / "track.json").write_text(json.dumps(TRACK[:1]), encoding="utf-8")
    with pytest.raises(ValueError, match="нет проезда"):
        cr.ride_fields(run_dir, "")


# ── Модель робота ────────────────────────────────────────────────────────────


def write_stl(path, tris):
    record = np.zeros(len(tris), np.dtype([("normal", "<f4", 3), ("tri", "<f4", (3, 3)), ("tail", "<u2")]))
    record["tri"] = tris
    path.write_bytes(b"model".ljust(80) + len(tris).to_bytes(4, "little") + record.tobytes())


def test_parts_are_put_where_the_joints_say(tmp_path):
    """Треугольник вдоль X, в мм; сустав поднят на метр и повёрнут на 90° вокруг Z — вершина уходит на Y."""
    package = tmp_path / "my_bot"
    (package / "meshes").mkdir(parents=True)
    write_stl(package / "meshes" / "arm.stl", np.array([[[0, 0, 0], [500, 0, 0], [0, 0, 200]]], dtype=float))
    urdf = package / "bot.urdf"
    urdf.write_text(
        """<robot name="my_bot"><link name="base"/>
        <link name="arm"><visual><origin xyz="0.1 0 0" rpy="0 0 0"/>
          <geometry><mesh filename="package://my_bot/meshes/arm.stl" scale="0.001 0.001 0.001"/></geometry>
          <material name="paint"><color rgba="1 0.5 0 1"/></material></visual></link>
        <joint name="turn" type="fixed"><parent link="base"/><child link="arm"/>
          <origin xyz="0 0 1" rpy="0 0 1.5707963"/></joint></robot>""",
        encoding="utf-8",
    )
    tris, rgb = cr.robot_mesh(urdf)
    assert np.allclose(tris, [[[0, 0.1, 1.0], [0, 0.6, 1.0], [0, 0.1, 1.2]]], atol=1e-6)
    assert rgb.tolist() == [[255, 128, 0]]


def test_a_tube_is_closed_and_faces_outwards(tmp_path):
    """Лидар в URDF — цилиндр. Движок рисует только лицевые грани: вывернутая или схлопнутая — дыра в модели."""
    urdf = tmp_path / "bot.urdf"
    urdf.write_text(
        """<robot name="my_bot"><link name="lidar"><visual><origin xyz="0 0 0.5" rpy="0 0 0"/>
          <geometry><cylinder radius="0.012" length="0.04"/></geometry>
          <material name="ink"><color rgba="0 0 0 1"/></material></visual></link></robot>""",
        encoding="utf-8",
    )
    tris, rgb = cr.robot_mesh(urdf)
    tris = tris - (0, 0, 0.5)
    assert len(tris) < len(cr.cylinder(0.012, 0.04)), "соседние вершины сошлись"
    assert np.allclose(np.abs(tris).max(axis=(0, 1)), [0.012, 0.012, 0.02], atol=0.001)
    outside = np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])) / 6  # объём от центра до грани
    assert (outside > 1e-12).all()
    assert outside.sum() == pytest.approx(np.pi * 0.012**2 * 0.04, rel=0.1), "замкнут: бок и обе крышки на месте"
    assert (rgb == 0).all()


def test_a_text_stl_is_refused(tmp_path):
    (tmp_path / "a.stl").write_text("solid a\nendsolid a\n" + " " * 100, encoding="utf-8")
    with pytest.raises(ValueError, match="не двоичный STL"):
        cr.read_stl(tmp_path / "a.stl")


def test_the_real_robot_stands_on_the_floor_and_fits_its_hull():
    tris, rgb = cr.robot_mesh(cr.URDF)
    low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
    assert len(tris) == len(rgb) > 5000
    assert abs(low[2]) < cr.MESH_CELL_M, "колёса — на нуле base_footprint (#6983); мельче клетки сетка упрощена"
    assert 0.4 < high[2] < 0.9
    hull = ROBOT_FOOTPRINT
    assert np.allclose([low[0], high[0], low[1], high[1]], [hull.x_min, hull.x_max, hull.y_min, hull.y_max], atol=0.01)


def test_cli_writes_the_file_the_studio_reads(run_dir, tmp_path, capsys):
    touch(run_dir, True)
    out = tmp_path / "ride.npz"
    assert cr.main([str(run_dir), str(out), "--title", "Зал"]) == 0
    with np.load(out, allow_pickle=False) as data:
        fields = {"grid", "floor", "cell_m", "origin", "track", "hull", "marks", "mesh_tris", "mesh_rgb", "meta"}
        assert set(data.files) == fields
        meta = json.loads(str(data["meta"]))
        assert data["mesh_tris"].dtype == np.float32 and data["mesh_rgb"].dtype == np.uint8
    said = capsys.readouterr().out
    assert meta["title"] == "Зал" and f"{meta['percent']} %" in said and "касаний 1" in said
