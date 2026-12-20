"""Каталог прогонов песочницы читается пачками: несколько ssh на весь каталог, а не по одному на каждый прогон.

Песочница — 192.168.2.132; в out/ полсотни каталогов прогонов, сессия студии читает каталог каждую ночь, пока на
песочнице идут серии. Гейт студии пропускает ``ls`` с несколькими путями, но отказывает команде длиннее 2048 знаков.
"""

import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_material as material  # noqa: E402

OUT = material.HIL_OUT


class Sandbox:
    """Песочница за гейтом: ``ls -1`` одного или нескольких путей, как GNU ls; отказ, как у studio_ro_gate.sh."""

    def __init__(self, tree):
        self.tree = tree  # путь → имена в каталоге; None — путь-файл
        self.commands = []

    def __call__(self, cmd, **kwargs):
        command = cmd[-1]
        self.commands.append(command)
        if len(command) > 2048:
            return subprocess.CompletedProcess(cmd, 126, "", "studio_ro_gate: deny: команда длиннее 2048")
        paths = command.split()[2:]
        if any(path not in self.tree for path in paths):
            return subprocess.CompletedProcess(cmd, 126, "", "studio_ro_gate: deny: нет такого пути")
        if len(paths) == 1:
            names = self.tree[paths[0]]
            return subprocess.CompletedProcess(cmd, 0, "".join(f"{name}\n" for name in (names or [paths[0]])), "")
        files = [path for path in paths if self.tree[path] is None]
        blocks = [f"{path}:\n" + "".join(f"{name}\n" for name in self.tree[path]) for path in paths if self.tree[path] is not None]
        listing = "".join(f"{path}\n" for path in files) + ("\n" if files and blocks else "") + "\n".join(blocks)
        return subprocess.CompletedProcess(cmd, 0, listing, "")


def sandbox_tree(runs=48):
    """out/ как на песочнице 20.12: кадры, файлы и полсотни прогонов; у каждого третьего нет maprec/poses.csv."""
    names = [f"depot4682_pathcalc_live2_20261116T1017{index:02d}Z_r{index}" for index in range(runs)]
    tree = {OUT: ["frames", "route.log", "world.sdf", "coverage", "maprec", *names]}
    tree[f"{OUT}/coverage"] = None
    for index, name in enumerate(names):
        tree[f"{OUT}/{name}"] = ["maprec", "route.log"] if index % 3 else ["route.log", "runvideo.log"]
        if index % 3:
            tree[f"{OUT}/{name}/maprec"] = ["meta.json", "poses.csv"] if index % 2 else ["meta.json"]
    return tree, names


class OneByOne:
    """Гейт старого вида — только ls: так каталог читался до пачек, с ним сверяется результат."""

    def __init__(self, tree):
        self.gate = material.Gate(runner=Sandbox(tree))

    def ls(self, path):
        return self.gate.ls(path)


def test_catalog_takes_a_few_ssh_sessions_and_finds_the_same_runs():
    tree, names = sandbox_tree()
    sandbox = Sandbox(tree)
    gate = material.Gate(runner=sandbox)
    catalog, reason = material.runs_catalog(gate)
    expected, expected_reason = material.runs_catalog(OneByOne(tree))
    assert (reason, expected_reason) == ("", "")
    assert catalog == expected
    assert [item["id"] for item in catalog if item["kind"] == "poses"] == [
        name for index, name in enumerate(names) if index % 3 and index % 2
    ]  # fmt: skip
    assert catalog[0]["id"] == material.TOP_RUN, "корень с кадрами и route.log — вид сверху"
    assert gate.calls <= 5, sandbox.commands
    assert all(len(command) <= 2048 for command in sandbox.commands), "гейт отказывает команде длиннее 2048"


def test_a_file_among_the_paths_and_a_single_path_are_listed_right():
    tree, _names = sandbox_tree(runs=2)
    gate = material.Gate(runner=Sandbox(tree))
    paths = [f"{OUT}/coverage", f"{OUT}/{_names[1]}"]
    found, reason = gate.ls_many(paths)
    assert reason == "" and found == {paths[0]: [], paths[1]: ["maprec", "route.log"]}
    assert gate.ls_many(paths[1:]) == ({paths[1]: ["maprec", "route.log"]}, "")
    assert gate.ls_many([]) == ({}, "")


def test_a_refused_batch_falls_back_to_one_by_one():
    tree, names = sandbox_tree(runs=6)
    sandbox = Sandbox(tree)
    gate = material.Gate(runner=sandbox)
    gone = f"{OUT}/{names[4]}"
    listed = sandbox.__call__

    def vanishing(cmd, **kwargs):
        done = listed(cmd, **kwargs)
        tree.pop(gone, None)  # прогон удалили между первым ls и пачкой: гейт откажет всей пачке
        return done

    gate.runner = vanishing
    catalog, reason = material.runs_catalog(gate)
    assert reason == "" and [item["id"] for item in catalog if item["kind"] == "poses"] == [names[1], names[5]]
    candidates = len(names) + 1  # и coverage: имя без точки — тоже кандидат, хотя это файл
    assert gate.calls == 1 + 1 + candidates, "после отказа пачке — по одному, как раньше"


def test_paths_are_split_under_the_gate_limit():
    paths = [f"/very/long/path/{index:03d}/" + "x" * 90 for index in range(60)]
    chunks = material._chunks(paths, 2000)
    assert [path for chunk in chunks for path in chunk] == paths
    assert all(len(" ".join(chunk)) <= 2000 for chunk in chunks) and len(chunks) > 1
    assert material._chunks(["y" * 3000], 2000) == [["y" * 3000]], "длинный путь — пачка сам по себе"
