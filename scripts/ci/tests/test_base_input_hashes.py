"""Хеш входов базовых образов (scripts/ci/gen_build_matrix.py, base_input_hashes).

Прогон 50661414856: повтор «L: Build Base Images» при всех слоях из кеша дал
ros2-zenoh и pcl новые digest — в истории образа плывёт время шага без слоя.
Новый digest базы ломает кеш FROM у сервисов. Теперь база получает тег по хешу
входов, и job с таким тегом в реестре её не собирает. Здесь проверяется, что
хеш меняется ровно тогда, когда меняется то, из чего база собирается.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT_PATH = REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"
REAL_MANIFEST = REPO_ROOT / "docker" / "build-manifest.yaml"

_SPEC = importlib.util.spec_from_file_location("gen_build_matrix_base_inputs", SCRIPT_PATH)
assert _SPEC is not None and _SPEC.loader is not None
gen = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(gen)  # type: ignore[union-attr]


# --- разбор Dockerfile -----------------------------------------------------


@pytest.mark.parametrize(
    ("dockerfile", "expected"),
    [
        ("FROM x\nCOPY a.txt /a.txt\n", ["a.txt"]),
        ("FROM x\nCOPY --chown=1:1 --chmod=644 a b/ /dst/\n", ["a", "b/"]),
        ('FROM x\nCOPY --link ["a b.txt", "c", "/dst/"]\n', ["a b.txt", "c"]),
        ("FROM x\nADD https://example.com/f.tgz /f.tgz\nADD local.tgz /\n", ["local.tgz"]),
        ("FROM x AS build\nFROM y\nCOPY --from=build /out /out\n", []),
        ("FROM x\ncopy \\\n    one \\\n    two \\\n    /dst/\n", ["one", "two"]),
        ("FROM x\n# COPY commented.txt /\nRUN echo 1 \\\n# COPY inner.txt /\n  && true\n", []),
        ("FROM x\nRUN <<EOF\nCOPY not-an-instruction /\nEOF\nCOPY real /real\n", ["real"]),
        ("FROM x\nCOPY <<EOF /etc/conf\nline\nEOF\n", []),
        ("FROM x\nRUN --mount=type=bind,source=scripts,target=/s ./s/run.sh\n", ["scripts"]),
        ("FROM x\nRUN --mount=type=cache,target=/var/cache/apt apt-get update\n", []),
        ("FROM x\nRUN --mount=type=bind,from=build,source=/out,target=/o true\n", []),
        ("FROM x\r\nCOPY a.txt /a.txt\r\n", ["a.txt"]),
    ],
)
def test_context_sources(dockerfile, expected):
    assert gen.dockerfile_context_sources(dockerfile) == expected


@pytest.mark.parametrize(
    "dockerfile",
    ["FROM x\nCOPY ${FILE} /dst\n", "FROM x\nCOPY onlyone\n", "FROM x\nADD $ARCHIVE /\n"],
)
def test_unresolvable_sources_are_refused(dockerfile):
    with pytest.raises(gen.ManifestError):
        gen.dockerfile_context_sources(dockerfile, "docker/base/Dockerfile.x")


def test_real_base_dockerfiles_copy_what_we_expect():
    """Если разбор пропустит COPY, хеш не увидит правку файла — сверка с тем, что в базах сейчас."""
    found = {
        name: gen.dockerfile_context_sources(
            (REPO_ROOT / "docker" / "base" / f"Dockerfile.{name}").read_text(encoding="utf-8")
        )
        for name in ("ros2-zenoh", "rtabmap", "depthai", "pcl")
    }
    assert found == {
        "ros2-zenoh": ["rmw_zenoh/default-configs.sha256"],
        "rtabmap": ["rmw_zenoh/default-configs.sha256", "rtabmap/rtabmap_pointmatcher.sh", "rtabmap/patches"],
        "depthai": ["rmw_zenoh/default-configs.sha256"],
        "pcl": [],
    }


def test_every_file_of_the_base_context_feeds_some_base_hash():
    """Файл в docker/base, который не копирует ни одна база, — признак COPY, мимо которого прошёл разбор."""
    manifest = gen.load_manifest(REAL_MANIFEST)
    section = manifest["base_images"]
    context = REPO_ROOT / section["build_context"]
    used = set()
    for image in section["images"].values():
        text = (REPO_ROOT / image["dockerfile"]).read_text(encoding="utf-8")
        for source in gen.dockerfile_context_sources(text, image["dockerfile"]):
            used.update(gen._context_files(context, source, image["dockerfile"]))
    dockerfiles = {REPO_ROOT / image["dockerfile"] for image in section["images"].values()}
    present = {path for path in context.rglob("*") if path.is_file() and "__pycache__" not in path.parts}
    assert sorted(p.relative_to(REPO_ROOT).as_posix() for p in present - used - dockerfiles) == []


# --- хеш на синтетическом репозитории ----------------------------------------


def _write(path: Path, text: str) -> None:
    """Байты как есть: write_text на Windows сам пишет CRLF, и тест «чекаут с CRLF» получил бы \\r\\r\\n."""
    path.write_bytes(text.encode("utf-8"))


def _repo(tmp_path: Path) -> tuple[Path, dict]:
    base = tmp_path / "docker" / "base"
    (base / "shared").mkdir(parents=True)
    (base / "only_c").mkdir()
    _write(base / "Dockerfile.a", "FROM upstream:tag\nCOPY shared/conf.txt /etc/conf.txt\n")
    _write(base / "Dockerfile.b", "ARG BASE_IMAGE\nFROM ${BASE_IMAGE}\nRUN true\n")
    _write(base / "Dockerfile.c", "FROM upstream:tag\nCOPY shared/conf.txt only_c/ /opt/\n")
    _write(base / "shared" / "conf.txt", "one\ntwo\n")
    _write(base / "only_c" / "build.sh", "#!/bin/sh\necho c\n")
    manifest = {
        "defaults": {
            "base_registry": "localhost:5000/krikz/rob_box_base",
            "ros_distro": "lyrical",
            "platform": "linux/arm64",
            "apt_proxy": "http://host.docker.internal:3142",
        },
        "base_images": {
            "registry": {"ghcr": "ghcr.io/krikz/rob_box_base"},
            "build_context": "docker/base",
            "images": {
                "a": {"dockerfile": "docker/base/Dockerfile.a"},
                "b": {"dockerfile": "docker/base/Dockerfile.b", "depends_on": ["a"]},
                "c": {"dockerfile": "docker/base/Dockerfile.c"},
            },
        },
    }
    return tmp_path, manifest


def _hashes(root: Path, manifest: dict, **kwargs) -> dict[str, str]:
    return gen.base_input_hashes(manifest, repo_root=root, **kwargs)


def test_editing_a_copied_file_changes_its_bases_and_their_dependents(tmp_path):
    root, manifest = _repo(tmp_path)
    before = _hashes(root, manifest)
    assert len(set(before.values())) == 3
    _write(root / "docker" / "base" / "shared" / "conf.txt", "one\nthree\n")
    after = _hashes(root, manifest)
    assert {name for name in before if before[name] != after[name]} == {"a", "b", "c"}


def test_editing_a_file_of_one_base_leaves_the_others(tmp_path):
    root, manifest = _repo(tmp_path)
    before = _hashes(root, manifest)
    _write(root / "docker" / "base" / "only_c" / "build.sh", "#!/bin/sh\necho changed\n")
    after = _hashes(root, manifest)
    assert {name for name in before if before[name] != after[name]} == {"c"}


def test_editing_a_dockerfile_changes_it_and_what_is_built_from_it(tmp_path):
    root, manifest = _repo(tmp_path)
    before = _hashes(root, manifest)
    dockerfile = root / "docker" / "base" / "Dockerfile.a"
    _write(dockerfile, dockerfile.read_bytes().decode("utf-8") + "RUN apt-get install -y something\n")
    after = _hashes(root, manifest)
    assert {name for name in before if before[name] != after[name]} == {"a", "b"}


def test_files_outside_the_copy_list_do_not_count(tmp_path):
    root, manifest = _repo(tmp_path)
    before = _hashes(root, manifest)
    _write(root / "docker" / "base" / "README.md", "notes\n")
    (root / "docker" / "base" / "only_c" / "__pycache__").mkdir()
    (root / "docker" / "base" / "only_c" / "__pycache__" / "x.pyc").write_bytes(b"\0")
    assert _hashes(root, manifest) == before


def test_crlf_checkout_gives_the_same_hash(tmp_path):
    root, manifest = _repo(tmp_path)
    before = _hashes(root, manifest)
    for path in (root / "docker" / "base").rglob("*"):
        if path.is_file():
            path.write_bytes(path.read_bytes().replace(b"\n", b"\r\n"))
    assert _hashes(root, manifest) == before


def test_apt_proxy_does_not_count_but_distro_and_platform_do(tmp_path):
    root, manifest = _repo(tmp_path)
    before = _hashes(root, manifest)
    manifest["defaults"]["apt_proxy"] = "http://elsewhere:3142"
    assert _hashes(root, manifest) == before
    assert _hashes(root, manifest, platform="linux/arm64") == before
    other_distro = _hashes(root, manifest, ros_distro="kilted")
    other_platform = _hashes(root, manifest, platform="linux/amd64")
    assert all(other_distro[name] != before[name] for name in before)
    assert all(other_platform[name] != before[name] for name in before)


def test_missing_copy_source_is_refused(tmp_path):
    root, manifest = _repo(tmp_path)
    (root / "docker" / "base" / "only_c" / "build.sh").unlink()
    (root / "docker" / "base" / "only_c").rmdir()
    with pytest.raises(gen.ManifestError, match="only_c"):
        _hashes(root, manifest)


def test_entries_carry_the_input_tag(tmp_path):
    root, manifest = _repo(tmp_path)
    hashes = _hashes(root, manifest)
    entries = gen.base_image_entries(manifest, repo_root=root)
    local = "localhost:5000/krikz/rob_box_base"
    for name, (entry,) in entries.items():
        assert entry["image"] == f"{local}:{name}-lyrical-in-{hashes[name]}"
        assert entry["tags"].splitlines()[-1] == entry["image"]
        assert entry["floating_tags"].splitlines() == [f"{local}:{name}-lyrical-latest", f"{local}:{name}-lyrical"]
    assert entries["b"][0]["build_args"].splitlines()[0] == f"BASE_IMAGE={local}:a-lyrical-latest"

    site = gen.base_image_entries(manifest, repo_root=root, platform="linux/amd64")
    assert site["a"][0]["image"].endswith("-amd64")
    assert all(tag.endswith("-amd64") for tag in site["a"][0]["floating_tags"].splitlines())


def test_cli_base_mode_prints_input_tags(capsys):
    assert gen.main(["--manifest", str(REAL_MANIFEST), "--mode", "base"]) == 0
    bases = json.loads(capsys.readouterr().out)
    hashes = gen.base_input_hashes(gen.load_manifest(REAL_MANIFEST))
    assert {name: entries[0]["image"].rsplit("-in-", 1)[1] for name, entries in bases.items()} == hashes
