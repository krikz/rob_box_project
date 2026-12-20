"""Факт о прогоне считает ДОСТИГНУТЫЕ цели, а не поставленные (20.12).

Пост 17.11 в канале: «Робот дошёл до 10 целей маршрута … маршрут в симуляции пройден». В route.log того прогона
достигнуты 2 цели из 10 (3 STATUS_ABORTED, 5 TIMEOUT). Факт «10 целей маршрута, 41 с симуляции» — про прогон, где все
10 целей отклонены (REJECTED), а робот не сдвинулся с места.
"""

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_facts as facts_mod  # noqa: E402
import studio_material as material  # noqa: E402
import studio_media as smedia  # noqa: E402

# Строки route.log прогона depot4682_tfdepth1_pr4750 (песочница, 16.11), сокращены до полей разбора.
ROUTE = "\n".join(
    [
        "15:35:50.100 GOAL_START M1 target=(-6.0,4.0,0) sim=1335.10 frame=1565",
        "15:36:10.450 GOAL_END M1 result=STATUS_ABORTED sim=1355.42 frame=1565 dur_sim=20.3 err=6.869",
        "15:36:12.000 GOAL_START M2 target=(-1.0,4.5,0) sim=1356.90 frame=1565",
        "15:36:20.507 GOAL_END M2 result=REJECTED sim=1365.48 frame=1565 dur_sim=8.5 err=4.618",
        "15:36:22.000 GOAL_START M3 target=(-1.0,-1.0,0) sim=1367.00 frame=1565",
        "15:37:40.366 GOAL_END M3 result=STATUS_SUCCEEDED sim=1445.34 frame=1565 dur_sim=78.4 err=0.221",
        "15:37:42.000 GOAL_START M4 target=(2.0,0.0,0) sim=1446.80 frame=1565",
        "15:41:01.957 GOAL_END M4 result=TIMEOUT sim=1646.93 frame=1565 dur_sim=200.1 err=3.153",
        "15:41:03.000 GOAL_START M5 target=(3.5,1.5,0) sim=1648.40 frame=1565",
        "15:42:10.996 GOAL_END M5 result=STATUS_SUCCEEDED sim=1715.97 frame=1565 dur_sim=67.5 err=0.245",
        "15:42:12.000 GOAL_START M6 target=(0.5,-2.0,0) sim=1717.10 frame=1565",
        "15:43:30.000 GOAL_END M6 result=SUCCEEDED sim=1795.00 frame=1565 dur_sim=77.9 err=0.190",
    ]
)


class Gate:
    def __init__(self, routes: dict):
        self.routes = routes

    def ls(self, path):
        if path == material.HIL_OUT:
            return list(self.routes), ""
        return ["meta.json", "poses.csv"], ""

    def ls_many(self, paths):
        return {path: (["maprec"] if path.count("/") == material.HIL_OUT.count("/") + 1 else ["meta.json", "poses.csv"])
                for path in paths}, ""  # fmt: skip

    def fetch(self, remote, local):
        local = Path(local)
        local.parent.mkdir(parents=True, exist_ok=True)
        run_id = remote[len(material.HIL_OUT) + 1:].split("/")[0]
        if remote.endswith("meta.json"):
            local.write_text(json.dumps({"map_snapshots": 966, "pose_rows": 14000, "sim_s": 1453}), encoding="utf-8")
        elif remote.endswith("route.log"):
            local.write_text(self.routes[run_id], encoding="utf-8")
        else:
            local.write_text("2026-11-16T15:59:44Z\n", encoding="utf-8")
        return ""


def test_route_outcome_counts_only_succeeded_goals():
    assert facts_mod._route_outcome(ROUTE) == (6, 3)
    assert facts_mod._route_goals(ROUTE) == 6, "поставленные цели — по-прежнему все GOAL_START"
    rejected = "\n".join(f"13:41:5{i}.0 GOAL_START M{i} x\n13:41:5{i}.5 GOAL_END M{i} result=REJECTED" for i in range(10))
    assert facts_mod._route_outcome(rejected) == (10, 0)


def test_partial_run_says_how_many_goals_were_reached_and_a_failed_run_is_withdrawn(tmp_path):
    rejected = "\n".join(f"13:41:5{i}.0 GOAL_START M{i} x\n13:41:5{i}.5 GOAL_END M{i} result=REJECTED" for i in range(10))
    routes = {"depot4682_tfdepth1_pr4750_20261116T1508Z": ROUTE, "depot4682_pr4750_20261116T132732Z_r1": rejected}
    withdrawn = []
    facts = facts_mod.collect_robot_runs(gate=Gate(routes), cache_dir=tmp_path, withdrawn=withdrawn)
    assert [fact["run_id"] for fact in facts] == ["depot4682_tfdepth1_pr4750_20261116T1508Z"]
    fact = facts[0]
    assert fact["claim"] == (
        "Прогон робота на складе в симуляторе 16.11: достигнуто 3 из 6 целей маршрута, 1453 с симуляции (24 минуты), "
        "966 снимков карты"
    )
    assert fact["numbers"]["goals"] == 3 and fact["numbers"]["goals_set"] == 6
    assert withdrawn == ["robot_run:depot4682_pr4750_20261116T132732Z_r1"], "все 10 целей отклонены — не материал"


def test_complete_run_keeps_the_short_claim_and_one_goal_is_not_material(tmp_path):
    done = "\n".join(
        f"08:2{i}:00.0 GOAL_START M{i} x\n08:2{i}:30.0 GOAL_END M{i} result=STATUS_SUCCEEDED" for i in range(4)
    )
    single = "08:20:00.0 GOAL_START M1 x\n08:20:30.0 GOAL_END M1 result=STATUS_SUCCEEDED"
    withdrawn = []
    facts = facts_mod.collect_robot_runs(
        gate=Gate({"depot5000_20261201T1000Z": done, "depot5001_m1yaw_20261201T1100Z": single}),
        cache_dir=tmp_path, withdrawn=withdrawn,
    )  # fmt: skip
    assert [fact["claim"] for fact in facts] == [
        "Робот прошёл склад в симуляторе 16.11: 4 цели маршрута, 1453 с симуляции (24 минуты), 966 снимков карты"
    ]
    assert withdrawn == ["robot_run:depot5001_m1yaw_20261201T1100Z"], "одна цель — отладочный заход (ADR-0171 §2а)"


def test_numbers_card_shows_reached_out_of_set():
    fact = {
        "kind": "robot_run", "key": "robot_run:r", "source": "журнал прогонов РОББОКС",
        "numbers": {"goals": 3, "goals_set": 6, "sim_s": 1453, "map_snapshots": 966},
    }  # fmt: skip
    spec = smedia.numbers_spec({"id": "p1", "fact_keys": ["robot_run:r"]}, [fact])
    goals = spec["items"][0]
    assert (goals["value"], goals["label"]) == (3, "из 6 целей маршрута достигнуто")
    complete = dict(fact, numbers={"goals": 4, "goals_set": 4, "sim_s": 1453, "map_snapshots": 966})
    label = smedia.numbers_spec({"id": "p1", "fact_keys": ["robot_run:r"]}, [complete])["items"][0]["label"]
    assert label == "цели маршрута пройдены"
