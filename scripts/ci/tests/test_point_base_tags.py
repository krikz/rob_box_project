"""scripts/ci/point_base_tags.py — плавающие теги базы на образ по хешу входов.

Job базы зовёт его, когда тег входов уже в реестре: сборки нет, а плавающие
теги должны смотреть на образ своих входов (после отката правки — на прежний).
Реестр здесь — фейк в памяти: манифесты по (репозиторий, ссылка), заголовок
Content-Type как у registry:2.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong"))

from chuangong.registry import Registry, Response  # noqa: E402

_SPEC = importlib.util.spec_from_file_location(
    "point_base_tags_under_test", REPO_ROOT / "scripts" / "ci" / "point_base_tags.py"
)
assert _SPEC is not None and _SPEC.loader is not None
point_base_tags = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(point_base_tags)  # type: ignore[union-attr]

REPO = "krikz/rob_box_base"
PREFIX = f"localhost:5000/{REPO}"
MEDIA = "application/vnd.docker.distribution.manifest.v2+json"


def _manifest(name: str) -> bytes:
    return json.dumps({"schemaVersion": 2, "mediaType": MEDIA, "config": {"digest": name}}).encode()


def _digest(data: bytes) -> str:
    return "sha256:" + hashlib.sha256(data).hexdigest()


class FakeRegistry:
    def __init__(self, manifests: dict[str, bytes], rewrite_on_put: bool = False) -> None:
        self.manifests = {(REPO, tag): (data, MEDIA) for tag, data in manifests.items()}
        self.puts: list[tuple[str, str, bytes]] = []
        self.rewrite_on_put = rewrite_on_put

    def open(self, method, url, headers, data):
        repo, kind, ref = url.split("/v2/", 1)[1].rsplit("/", 2)
        assert kind == "manifests"
        if method == "PUT":
            media = headers["Content-Type"]
            self.puts.append((ref, media, data))
            stored = data + b" " if self.rewrite_on_put else data
            self.manifests[(repo, ref)] = (stored, media)
            return Response(201, {}, b"")
        found = self.manifests.get((repo, ref))
        if found is None:
            return Response(404, {}, b"")
        body, media = found
        return Response(200, {"content-type": media, "docker-content-digest": _digest(body)}, body)


def _point(fake: FakeRegistry, *tags: str) -> list[str]:
    registry = Registry("http://localhost:5000", fake)
    return point_base_tags.point(registry, f"{PREFIX}:ros2-zenoh-lyrical-in-0123456789ab", list(tags))


def test_tags_already_on_the_input_image_are_left_alone():
    image = _manifest("same")
    fake = FakeRegistry(
        {
            "ros2-zenoh-lyrical-in-0123456789ab": image,
            "ros2-zenoh-lyrical-latest": image,
            "ros2-zenoh-lyrical": image,
        }
    )
    lines = _point(fake, f"{PREFIX}:ros2-zenoh-lyrical-latest", f"{PREFIX}:ros2-zenoh-lyrical")
    assert fake.puts == []
    assert lines == [
        f"{REPO}:ros2-zenoh-lyrical-latest: уже {_digest(image)}",
        f"{REPO}:ros2-zenoh-lyrical: уже {_digest(image)}",
    ]


def test_moved_or_missing_tags_get_the_same_manifest_bytes():
    image, other = _manifest("inputs"), _manifest("rebuilt-from-cache")
    fake = FakeRegistry({"ros2-zenoh-lyrical-in-0123456789ab": image, "ros2-zenoh-lyrical-latest": other})
    lines = _point(fake, f"{PREFIX}:ros2-zenoh-lyrical-latest", f"{PREFIX}:ros2-zenoh-lyrical")
    assert fake.puts == [
        ("ros2-zenoh-lyrical-latest", MEDIA, image),
        ("ros2-zenoh-lyrical", MEDIA, image),
    ]
    assert lines == [
        f"{REPO}:ros2-zenoh-lyrical-latest: было {_digest(other)}, стало {_digest(image)}",
        f"{REPO}:ros2-zenoh-lyrical: было нет, стало {_digest(image)}",
    ]


def test_missing_input_image_is_an_error_and_nothing_is_written():
    fake = FakeRegistry({"ros2-zenoh-lyrical": _manifest("old")})
    with pytest.raises(point_base_tags.PointError, match="образа входов нет"):
        _point(fake, f"{PREFIX}:ros2-zenoh-lyrical")
    assert fake.puts == []


def test_tag_of_another_repository_is_refused_before_any_write():
    fake = FakeRegistry({"ros2-zenoh-lyrical-in-0123456789ab": _manifest("inputs")})
    with pytest.raises(point_base_tags.PointError, match="другой репозиторий"):
        _point(fake, f"{PREFIX}:ros2-zenoh-lyrical", "localhost:5000/krikz/rob_box:ros2-zenoh-lyrical")
    assert fake.puts == []


def test_registry_that_stores_other_bytes_is_caught():
    fake = FakeRegistry({"ros2-zenoh-lyrical-in-0123456789ab": _manifest("inputs")}, rewrite_on_put=True)
    with pytest.raises(point_base_tags.PointError, match="после записи"):
        _point(fake, f"{PREFIX}:ros2-zenoh-lyrical")


@pytest.mark.parametrize(
    "ref",
    ["ros2-zenoh-lyrical", "localhost:5000/krikz/rob_box_base", f"{PREFIX}@sha256:{'0' * 64}"],
)
def test_malformed_refs_are_refused(ref):
    with pytest.raises(point_base_tags.PointError):
        point_base_tags.split_ref(ref)


def test_main_reports_a_missing_input_image(monkeypatch, capsys):
    fake = FakeRegistry({})
    monkeypatch.setattr(point_base_tags, "Registry", lambda base: Registry(base, fake))
    code = point_base_tags.main(
        ["--image", f"{PREFIX}:pcl-lyrical-in-0123456789ab", f"{PREFIX}:pcl-lyrical"]
    )
    assert code == 1
    assert "::error::point_base_tags:" in capsys.readouterr().err


def test_main_prints_one_line_per_tag(monkeypatch, capsys):
    image = _manifest("inputs")
    fake = FakeRegistry({"pcl-lyrical-in-0123456789ab": image})
    monkeypatch.setattr(point_base_tags, "Registry", lambda base: Registry(base, fake))
    code = point_base_tags.main(
        ["--image", f"{PREFIX}:pcl-lyrical-in-0123456789ab", f"{PREFIX}:pcl-lyrical-latest", f"{PREFIX}:pcl-lyrical"]
    )
    assert code == 0
    assert capsys.readouterr().out.splitlines() == [
        f"{REPO}:pcl-lyrical-latest: было нет, стало {_digest(image)}",
        f"{REPO}:pcl-lyrical: было нет, стало {_digest(image)}",
    ]
