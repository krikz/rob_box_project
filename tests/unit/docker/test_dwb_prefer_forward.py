"""Вес критика PreferForward: у двери ничья не достаётся ходу назад, а «сдай назад» остаётся ходом назад (#4475).

DWB берёт образец с наименьшим итогом оценки, а при равенстве — первый по порядку (dwb_local_planner.cpp,
строгое «меньше»). Образцы перебираются от наименьшей vx, то есть от хода назад. У дверного проёма оценки
сеточных критиков на длине траектории 0.16–0.22 м совпадают до десятой (§15.3 исследования), и ничья достаётся
ходу назад. Один такт с vx < 0 — и критик Oscillation запирает ход вперёд (test_oscillation_reset_time.py).

PreferForward (nav2_dwb_controller/dwb_critics/src/prefer_forward.cpp Nav2 1.1.20 a0970867, sha256
7348db2b848937cd221cf5fdf4a67edde6482b6ae7705ac038c8a78056a16579) прибавляет к итогу scale × штраф: penalty —
ходу назад и ходу медленнее strafe_x при |wz| < strafe_theta, иначе |wz| × theta_scale. Здесь копия этого правила
и правила выбора DWB. В Nav2 1.5.4 (Lyrical, c98a7dba) условия штрафа и строгое сравнение итогов те же.

Критик не знает, куда ведёт путь, поэтому тот же штраф получает и ход назад, который нужен: цель в 0.8 м позади с
тем же курсом (turn_before_follow разворота там не делает — «короткий путь назад, DWB пятится»). Выигрыш такого хода
по сеточным критикам — несколько клеток GoalDist и GoalAlign, 1.5–5.9 в итоге. Вес критика — между двумя записями:

* fixtures/dwb_prefer_forward_door_ticks.json — десять тактов срыва у двери боевой настройки (HIL 10.12.2026,
  сеанс d3). В каждом был законный образец «вперёд» не медленнее 0.10 м/с, а выбран ход назад; в двух итоги
  «назад» и «вперёд» равны до тысячной, ещё в трёх «вперёд» хуже не больше чем на 0.5;
* fixtures/dwb_prefer_forward_back_up_ticks.json — двадцать тактов хода назад на сцене back_up стенда разворотов
  (HIL 11.12.2026), боевая настройка, обрыв оценки образцов выключен, чтобы у каждого был полный итог.

Обе записи сокращены до лучшего образца на каждую пару (vx, |wz| < 0.2 или нет) — при theta_scale 0 и
strafe_theta 0.2 штраф зависит только от этой пары, поэтому выбор по сокращённой записи тот же, что по всем 860
образцам (тесты сверяют это с записанным выбором).

Это ответ про один такт в записанном состоянии. Что робот делает с настройкой дальше — HIL, числа в комментарии
nav2_params.yaml: scale 3 на back_up дал 25.9 и 35.7 с с восстановлением против 6.7 с без критика.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
FIXTURES = Path(__file__).resolve().parent / "fixtures"
NAV2_PARAMS = ROOT / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

DOOR_RECORD = json.loads((FIXTURES / "dwb_prefer_forward_door_ticks.json").read_text(encoding="utf-8"))
DOOR_TICKS = DOOR_RECORD["ticks"]
BACK_UP_RECORD = json.loads((FIXTURES / "dwb_prefer_forward_back_up_ticks.json").read_text(encoding="utf-8"))
BACK_UP_TICKS = BACK_UP_RECORD["ticks"]
FORWARD_MPS = 0.10
#: Вес, с которым правка шла в HIL первой (сеансы d4, d5, d7): двери проходит, «сдай назад» ломает.
REJECTED_SCALE = 3.0


def _follow_path() -> dict:
    return yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]["FollowPath"]


def _configured() -> dict:
    follow_path = _follow_path()
    return {
        name: follow_path[f"PreferForward.{name}"]
        for name in ("scale", "penalty", "strafe_x", "strafe_theta", "theta_scale")
    }


def prefer_forward(vx: float, wz: float, config: dict) -> float:
    """Копия PreferForwardCritic::scoreTrajectory."""
    if vx < 0.0:
        return config["penalty"]
    if vx < config["strafe_x"] and abs(wz) < config["strafe_theta"]:
        return config["penalty"]
    return abs(wz) * config["theta_scale"]


def choose(tick: dict, config: dict | None) -> tuple[float, float]:
    """Выбор DWB: наименьший итог, при равенстве — первый по порядку образцов."""
    best_total = None
    best = (0.0, 0.0)
    for _index, vx, wz, total in sorted(tick["candidates"]):
        value = total if config is None else total + config["scale"] * prefer_forward(vx, wz, config)
        if best_total is None or value < best_total:
            best_total = value
            best = (vx, wz)
    return best


def _best_forward_total(tick: dict) -> float:
    return min(total for _index, vx, _wz, total in tick["candidates"] if vx >= FORWARD_MPS)


def _backward_count(ticks: list, config: dict) -> int:
    return sum(1 for tick in ticks if choose(tick, config)[0] < 0.0)


def test_door_record_is_ten_ticks_where_forward_was_legal_and_backward_was_chosen():
    assert len(DOOR_TICKS) == 10
    for tick in DOOR_TICKS:
        assert tick["legal_forward"] > 0, tick["source"]
        assert tick["chosen"][0] < 0.0, tick["source"]


def test_back_up_record_is_twenty_ticks_of_reverse_with_full_scores():
    assert len(BACK_UP_TICKS) == 20
    for tick in BACK_UP_TICKS:
        assert tick["chosen"][0] < 0.0, tick["t"]
        # Отказов критиков почти нет: сцена — свободный пол, из 860 образцов законны все или почти все.
        assert tick["legal"] >= 800, tick["t"]


@pytest.mark.parametrize("ticks", [DOOR_TICKS, BACK_UP_TICKS], ids=["door", "back_up"])
def test_copy_of_the_selection_rule_reproduces_the_recorded_choice(ticks):
    """Без критика копия правила выбирает тот же образец, что DWB на стенде, — по сокращённой записи."""
    for tick in ticks:
        vx, wz = choose(tick, None)
        assert (vx, wz) == pytest.approx(tuple(tick["chosen"][:2]), abs=1e-4), tick["t"]


def test_backward_wins_exact_ties_by_sample_order():
    """В двух тактах лучший «вперёд» и выбранный «назад» равны до тысячной: ничью решил порядок перебора."""
    margins = [_best_forward_total(tick) - tick["chosen"][2] for tick in DOOR_TICKS]

    assert sum(1 for margin in margins if abs(margin) < 1e-3) == 2
    assert sum(1 for margin in margins if 1e-3 <= margin <= 0.5 + 1e-6) == 3
    assert all(margin >= -1e-3 for margin in margins), "«вперёд» нигде не был строго лучше выбранного"


def _free_margin(tick: dict, config: dict) -> float:
    """Насколько лучший образец без штрафа хуже лучшего со штрафом (ход назад или «почти стоять») — до критика."""
    charged = min(total for _index, vx, wz, total in tick["candidates"] if prefer_forward(vx, wz, config) > 0.0)
    free = min(total for _index, vx, wz, total in tick["candidates"] if prefer_forward(vx, wz, config) == 0.0)
    return free - charged


def test_weight_sits_between_the_two_records():
    """Вес больше проигрыша образцов без штрафа у двери в девяти тактах из десяти и меньше выигрыша хода назад в 19.

    У двери образец без штрафа (ход от 0.10 м/с или поворот на месте) хуже выбранного хода назад на 0–1.6 в девяти
    тактах и на 2.8 в одном. На «сдай назад» ход назад лучше любого образца без штрафа на 1.5 в одном такте и на
    2.2–5.9 в остальных. HIL на этаже: с весом 1.5 — три срыва FollowPath на 24 этапа маршрута, с 2.0 и 3.0 — ни одного.
    """
    config = _configured()
    weight = config["scale"] * config["penalty"]
    door = sorted(_free_margin(tick, config) for tick in DOOR_TICKS)
    back_up = sorted(_free_margin(tick, config) for tick in BACK_UP_TICKS)

    assert door == pytest.approx([0.0, 0.0, 0.0, 0.0, 0.3, 0.476, 0.5, 1.1, 1.6, 2.8], abs=1e-3)
    assert back_up[:2] == pytest.approx([1.5, 2.176], abs=1e-3)
    assert back_up[-1] == pytest.approx(5.9, abs=1e-3)
    assert door[8] < weight < back_up[1]


def test_configured_critic_takes_most_door_ticks_away_from_backward():
    config = _configured()
    choices = [choose(tick, config) for tick in DOOR_TICKS]

    # Из десяти тактов срыва ход назад остаётся в одном — там он лучше любого образца без штрафа на 2.8.
    assert sum(1 for vx, _wz in choices if vx < 0.0) == 1
    # В шести выбран ход вперёд не медленнее 0.10 м/с, в трёх — поворот на месте.
    assert sum(1 for vx, _wz in choices if vx >= FORWARD_MPS) == 6
    assert sum(1 for vx, wz in choices if 0.0 <= vx < FORWARD_MPS and abs(wz) >= config["strafe_theta"]) == 3
    # Оба такта с точной ничьей достаются ходу вперёд.
    tied = [index for index, tick in enumerate(DOOR_TICKS) if abs(_best_forward_total(tick) - tick["chosen"][2]) < 1e-3]
    assert all(choices[index][0] >= FORWARD_MPS for index in tied)


def test_configured_critic_keeps_reverse_on_the_back_up_record():
    """«Сдай назад» остаётся ходом назад в 19 записанных тактах из 20: штраф больше выигрыша хода назад в одном (1.5).

    Один такт «вперёд» — это смена знака vx, и Oscillation полсекунды держит запрет уже на ход назад. В HIL с этим
    весом back_up идёт 8.6–15.5 с вместо 6.7 с (четыре прогона, числа — в комментарии nav2_params.yaml), без
    восстановлений.
    """
    assert _backward_count(BACK_UP_TICKS, _configured()) == 19


def test_scale_three_takes_reverse_away_from_the_back_up_record():
    """Вес 3 двери проходит (на десяти тактах срыва хода назад нет), но у «сдай назад» забирает шесть тактов из 20.

    В HIL это 25.9 и 35.7 с с одним восстановлением каждый вместо 6.7 с: 33 и 23 смены знака vx, робот топчется.
    """
    heavy = {**_configured(), "scale": REJECTED_SCALE}

    assert _backward_count(DOOR_TICKS, heavy) == 0
    assert _backward_count(BACK_UP_TICKS, heavy) == 14
    assert _configured()["scale"] < REJECTED_SCALE


def test_half_a_point_of_scale_is_not_enough():
    """Слабый штраф ничьи решает, а близкие проигрыши — нет: при scale 0.5 ход назад остаётся в четырёх тактах."""
    weak = {**_configured(), "scale": 0.5}

    assert _backward_count(DOOR_TICKS, weak) == 4


def test_penalising_only_backward_leaves_the_robot_standing():
    """strafe_x 0 (штраф только ходу назад) убирает ход назад, но «вперёд» берёт в одном такте из десяти.

    Остальное — образцы медленнее 0.05 м/с и поворот на месте: в симе робот ползёт (HIL, scale 3: ноль
    восстановлений, но этап в сторону room_202 шёл дольше боевой, медиана 69.8 с против 63.1), а у настоящего
    шасси ниже 0.05 м/с колёса не идут (min_speed_xy в nav2_params.yaml).
    """
    back_only = {**_configured(), "scale": REJECTED_SCALE, "strafe_x": 0.0}
    choices = [choose(tick, back_only) for tick in DOOR_TICKS]

    assert all(vx >= 0.0 for vx, _wz in choices)
    assert sum(1 for vx, _wz in choices if vx >= FORWARD_MPS) == 1


def test_params_file_lists_the_critic_and_matches_the_record_reduction():
    follow_path = _follow_path()
    config = _configured()

    assert (
        follow_path["critics"][-1] == "PreferForward"
    ), "критик стоит последним: отказы ObstacleFootprint и Oscillation идут раньше"
    assert "Oscillation" in follow_path["critics"] and "ObstacleFootprint" in follow_path["critics"]
    assert config["scale"] == pytest.approx(2.0)
    assert config["penalty"] == pytest.approx(1.0)
    assert config["strafe_x"] == pytest.approx(FORWARD_MPS)
    # Записи сокращены под эти два значения: при других штраф зависит не только от пары (vx, |wz| < 0.2).
    assert config["strafe_theta"] == pytest.approx(DOOR_RECORD["strafe_theta_of_reduction"])
    assert config["strafe_theta"] == pytest.approx(BACK_UP_RECORD["strafe_theta_of_reduction"])
    assert config["theta_scale"] == pytest.approx(0.0)
    # Ход назад остаётся в наборе образцов: критик делает его дороже, а не запрещает.
    assert follow_path["min_vel_x"] < 0.0
