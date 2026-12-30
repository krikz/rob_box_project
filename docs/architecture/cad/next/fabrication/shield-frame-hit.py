"""How hard a hit the welded shield frame takes: bends it in CalculiX, prints speed against dent, draws frame-hit.jpg.

Run it with the Python that comes with FreeCAD, gmsh and ccx lie next to it; it takes about ten minutes:
    "C:/Program Files/FreeCAD 1.1/bin/python.exe" shield-frame-hit.py
The obstacle is rigid and only the frame gives way, so the forces are the upper bound. Half of the frame, millimetres.
"""

import re
import subprocess
import sys
import tempfile
from pathlib import Path

import FreeCAD
import matplotlib
import numpy as np
import Part

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = Path(__file__).resolve().parent
TOOLS = Path(sys.executable).resolve().parent
MASS = 45.0  # kg, the robot by the model
SPEEDS = (0.2, 0.3, 0.5, 1.0)  # m/s
STEEL = ((245, 0), (300, 0.03), (370, 0.12), (430, 0.25))  # St3: stress in MPa against plastic strain
PARTS = ("FrameTube", "FrameArmLeft", "FrameGussetLeft", "AngleA", "FrameSpacerLeft")
MESH = """SetFactory("OpenCASCADE");
Geometry.OCCTargetUnit = "MM";
Merge "half.step";
Mesh.MeshSizeMax = 5;
Mesh.MeshSizeMin = 2.4;
Mesh.MeshSizeFromCurvature = 16;
Mesh.ElementOrder = 2;
Mesh.SecondOrderLinear = 1;
Physical Volume("frame") = {1};
"""


def half_frame(path):
    """The left half of the frame in one solid. The gusset stands 0.3 mm off the tube, the seam closes the gap."""
    document = FreeCAD.openDocument(str(HERE / "robbox-shield.FCStd"), True)
    sheet = document.getObject("Params")
    solid = document.getObject(PARTS[0]).Shape
    for name in PARTS[1:]:
        solid = solid.fuse(document.getObject(name).Shape)
    axis = FreeCAD.Vector(sheet.fb_x.Value, 0, sheet.fb_z.Value)
    gusset = document.getObject("FrameGussetLeft").Shape.BoundBox
    seam_start = axis + FreeCAD.Vector(0, gusset.YMin - 1.5, 0)
    length = gusset.YLength + 3
    radius = sheet.fb_d.Value / 2
    along = FreeCAD.Vector(0, 1, 0)
    ring = Part.makeCylinder(radius + 1.2, length, seam_start, along)
    ring = ring.cut(Part.makeCylinder(radius - 1, length, seam_start, along))
    behind = Part.makeBox(12, length, 12, seam_start + FreeCAD.Vector(-12, 0, 0))
    solid = solid.fuse(ring.common(behind))
    solid = solid.common(Part.makeBox(200, 200, 400, FreeCAD.Vector(150, 0, -100))).removeSplitter()
    if len(solid.Solids) != 1:
        raise SystemExit(f"the frame fell into {len(solid.Solids)} pieces")
    solid.exportStep(str(path))


def read_mesh(path):
    """Nodes and ten-node tetrahedra from the file of gmsh."""
    nodes, elements, mode = {}, [], ""
    for line in path.read_text().splitlines():
        if line.startswith("*"):
            head = line.upper().replace(" ", "")
            mode = "node" if head.startswith("*NODE") else "tetra" if "C3D10" in head else ""
        elif mode == "node":
            number, *place = line.split(",")
            nodes[int(number)] = tuple(float(value) for value in place)
        elif mode == "tetra":
            elements.append([int(value) for value in line.split(",") if value.strip()])
    used = {number for element in elements for number in element[1:]}
    return {number: place for number, place in nodes.items() if number in used}, elements


def deck(path, nodes, elements, hit, travel):
    """Push the nodes of the hit back by travel; the spacers stand on the front wall, the middle plane is a mirror."""

    def node_set(name, numbers):
        return [f"*NSET, NSET={name}", *(f"{number}," for number in numbers)]

    wall = min(x for x, _, _ in nodes.values())
    lines = ["*NODE, NSET=NALL", *(f"{number}, {x}, {y}, {z}" for number, (x, y, z) in nodes.items())]
    lines += ["*ELEMENT, TYPE=C3D10, ELSET=EALL", *(", ".join(map(str, element)) for element in elements)]
    lines += node_set("WALL", [number for number, place in nodes.items() if place[0] < wall + 0.02])
    lines += node_set("MIDDLE", [number for number, place in nodes.items() if abs(place[1]) < 0.01])
    lines += node_set("HIT", hit)
    lines += ["*MATERIAL, NAME=STEEL", "*ELASTIC", "210000, 0.3", "*PLASTIC", *(f"{s}, {e}" for s, e in STEEL)]
    lines += ["*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL", "*BOUNDARY", "WALL, 1, 3, 0", "MIDDLE, 2, 2, 0"]
    lines += ["*STEP, INC=80, NLGEOM", "*STATIC", "0.02, 1.0, 1e-5, 0.08", "*BOUNDARY", f"HIT, 1, 1, {-travel}"]
    lines += ["*NODE PRINT, NSET=HIT, TOTALS=ONLY", "RF", "*NODE FILE", "U", "*EL FILE", "PEEQ", "*END STEP"]
    path.write_text("\n".join(lines) + "\n")


def solve(folder, name, nodes, elements, hit, travel):
    """Rows of (travel, force, energy in joules) for the whole frame, and the results of every step."""
    deck(folder / f"{name}.inp", nodes, elements, hit, travel)
    subprocess.run([TOOLS / "ccx", "-i", name], cwd=folder, check=True, stdout=subprocess.DEVNULL)
    number = r"\s+([-+.\dE]+)"
    rows = [(0.0, 0.0, 0.0)]
    for part, force in re.findall(rf"set HIT and time{number}{number}", (folder / f"{name}.dat").read_text()):
        path, push = float(part) * travel, -2 * float(force)
        rows.append((path, push, rows[-1][2] + (push + rows[-1][1]) / 2 * (path - rows[-1][0]) / 1000))
    return rows, read_steps(folder / f"{name}.frd")


def read_steps(path):
    """Displacement and plastic strain in the nodes, step by step."""
    steps, block = [], None
    with path.open() as lines:
        for line in lines:
            if line.startswith(" -4"):
                name = line[5:13].strip()
                if name == "DISP":
                    steps.append({"DISP": {}, "PE": {}})
                block = steps[-1].get(name)
            elif line.startswith(" -3"):
                block = None
            elif block is not None and line.startswith(" -1"):
                values = line[13:].rstrip("\n")
                block[int(line[3:13])] = [float(values[at : at + 12]) for at in range(0, len(values), 12)]
    return steps


def dent(rows, speed):
    """How far the frame goes at this speed, what force it meets and how much of the way stays."""
    paths, forces, energies = zip(*rows)
    path = float(np.interp(MASS * speed**2 / 2, energies, paths))
    force = float(np.interp(path, paths, forces))
    return path, force, max(0.0, path - force * paths[1] / forces[1])


def skin(elements):
    """Outer triangles of the mesh: the faces that belong to one tetrahedron only."""
    faces = {}
    for element in elements:
        for trio in ((1, 2, 3), (1, 4, 2), (2, 4, 3), (3, 4, 1)):
            face = tuple(element[index] for index in trio)
            faces[frozenset(face)] = None if frozenset(face) in faces else face
    return [face for face in faces.values() if face]


def picture(path, nodes, elements, steps):
    """The frame before and after, the bent metal in yellow and red."""
    colours = matplotlib.colors.LinearSegmentedColormap.from_list("steel", ["#AEB9C9", "#F2C14E", "#D7263D"])
    light = np.array([0.52, -0.33, 0.71])
    faces = [face for face in skin(elements) if any(abs(nodes[number][1]) > 0.01 for number in face)]
    figure = plt.figure(figsize=(11, 5.6), dpi=120)
    for column, (title, step) in enumerate(steps):
        axes = figure.add_axes((0.5 * column - 0.06, -0.12, 0.62, 1.16), projection="3d", proj_type="ortho")
        shapes, paint = [], []
        for face in faces:
            corners = np.array([nodes[number] for number in face])
            strain = 0.0
            if step:
                corners = corners + np.array([step["DISP"][number][:3] for number in face])
                strain = np.mean([step["PE"][number][0] for number in face])
            for mirror in (1, -1):
                corner = corners * (1, mirror, 1)
                normal = np.cross(corner[1] - corner[0], corner[2] - corner[0])
                shade = 0.62 + 0.38 * abs(normal @ light) / (np.linalg.norm(normal) or 1)
                shapes.append(corner)
                paint.append([shade * value for value in colours(min(1, strain / 0.08))[:3]])
        axes.add_collection3d(Poly3DCollection(shapes, facecolors=paint, edgecolors="none"))
        axes.set(xlim=(190, 300), ylim=(-120, 120), zlim=(-15, 190))
        axes.set_box_aspect((110, 240, 205))
        axes.view_init(elev=14, azim=-62)
        axes.set_axis_off()
        figure.text(0.03 + 0.5 * column, 0.93, title, fontsize=14, weight="bold", color="#161A22")
    figure.savefig(path, facecolor="white")


def main():
    with tempfile.TemporaryDirectory() as name:
        folder = Path(name)
        half_frame(folder / "half.step")
        (folder / "half.geo").write_text(MESH)
        command = [TOOLS / "gmsh", "-3", "-format", "inp", "-o", "mesh.inp", "half.geo"]
        subprocess.run(command, cwd=folder, check=True, stdout=subprocess.DEVNULL)
        nodes, elements = read_mesh(folder / "mesh.inp")
        front = max(place[0] for place in nodes.values() if place[2] < 5)
        flange = max(place[0] for place in nodes.values())
        places = {
            "low": ([n for n, (x, y, z) in nodes.items() if x > front - 3 and y <= 20 and z < 6], 24.0),
            "high": ([n for n, (x, y, z) in nodes.items() if x > flange - 0.1 and y <= 20 and 160 < z < 183], 3.0),
        }
        for place, (hit, travel) in places.items():
            rows, steps = solve(folder, place, nodes, elements, hit, travel)
            print(f"{place}: {len(rows) - 1} steps")
            for speed in SPEEDS:
                path, force, stays = dent(rows, speed)
                print(f"  {speed:.1f} m/s: goes back {path:.1f} mm, {stays:.1f} stays, force {force:.0f} N")
            if place == "low":
                path = dent(rows, 1.0)[0]
                bent = steps[min(range(len(steps)), key=lambda index: abs(rows[index + 1][0] - path))]
                picture(HERE / "frame-hit.jpg", nodes, elements, (("Как сварили", None), ("После удара на 1 м/с", bent)))


if __name__ == "__main__":
    main()
