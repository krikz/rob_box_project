import math
from pathlib import Path

import yaml


REPO_ROOT = Path(__file__).resolve().parents[2]
NAV2_CONFIG = REPO_ROOT / "docker/main/config/nav2/nav2_params.yaml"

#: Радиус инфляции глобальной карты (#4468): уклон стоимости до оси коридора, а не плато посередине.
GLOBAL_INFLATION_RADIUS_M = 1.5


def _circumscribed_with_padding(params):
    pad = params["footprint_padding"]
    corners = yaml.safe_load(params["footprint"])
    return max(math.hypot(abs(x) + pad, abs(y) + pad) for x, y in corners)


def test_nav2_costmaps_use_reduced_inflation_radius():
    """Нижняя граница inflation_radius — описанный радиус габарита с padding + ~0.10 м (как у круга 0.45 + 0.10).

    С 04.11 padding 0.03: описанный 0.473 → 0.57 (было 0.55 при padding 0.01).
    С 05.11 padding 0.02 был временно (HIL, #4365); решением Шифу 05.11 вернули 0.03 —
    безопасность не ослабляем, проём ограничиваем (docs/shifu-decisions.md).

    Локальная карта стоит ровно на этой границе: она про корпус в проёме. Глобальная с 09.12 (#4468)
    шире — 1.5 м: с 0.57 в коридоре 2.3 м посередине плато без уклона, путь NavFn идёт по его краю и
    режет угол в дверь наискось (docs/research/2026-11-05-nav2-hil-tuning.md §15.7). Вписанный радиус
    у обеих карт один: где робот проходит, от радиуса инфляции не зависит.
    """
    config = yaml.safe_load(NAV2_CONFIG.read_text(encoding="utf-8"))

    floor_m = {}
    for cm in ("local_costmap", "global_costmap"):
        params = config[cm][cm]["ros__parameters"]
        floor_m[cm] = round(_circumscribed_with_padding(params) + 0.10, 2)
        assert floor_m[cm] == 0.57, (cm, floor_m[cm])

    local = config["local_costmap"]["local_costmap"]["ros__parameters"][
        "inflation_layer"
    ]
    assert local["inflation_radius"] == floor_m["local_costmap"]

    global_layer = config["global_costmap"]["global_costmap"]["ros__parameters"][
        "inflation_layer"
    ]
    assert global_layer["inflation_radius"] == GLOBAL_INFLATION_RADIUS_M
    assert global_layer["inflation_radius"] >= floor_m["global_costmap"]
    # Тот же спад, что у локальной карты: стоимость у стены одна и та же, глобальная только тянется дальше.
    assert global_layer["cost_scaling_factor"] == local["cost_scaling_factor"]
