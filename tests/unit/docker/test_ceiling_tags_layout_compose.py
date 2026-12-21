"""``perception`` на Main Pi читает раскладку меток потолка активной карты из тома карт — только чтение (#6760)."""

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
MAIN = REPO / "docker" / "main" / "docker-compose.yaml"


def _volumes(service):
    return yaml.safe_load(MAIN.read_text(encoding="utf-8"))["services"][service]["volumes"]


def test_perception_sees_the_maps_read_only():
    """Карты и ``/maps/.active_db`` пишет только ``rtabmap``; ``perception`` их лишь читает."""
    maps = [volume for volume in _volumes("perception") if volume.split(":")[1:2] == ["/maps"]]
    assert maps == ["./maps:/maps:ro"]


def test_perception_and_rtabmap_share_the_same_maps_directory():
    rtabmap = [volume for volume in _volumes("rtabmap") if volume.split(":")[1:2] == ["/maps"]]
    assert [volume.split(":")[0] for volume in rtabmap] == ["./maps"]
