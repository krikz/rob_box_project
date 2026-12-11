"""Запрет критика Oscillation снимается и по времени: полсекунды, а не «пока корпус не сдвинется» (#4475).

Механизм — nav2_dwb_controller/dwb_critics/src/oscillation.cpp пина Nav2 a0970867 (sha256
0cc39942d7b18e35610a6cccc4c0dc68f93baae88ffa9e146127f553c3249dae). Смена знака выбранной команды по vx —
а на ходу медленнее x_only_threshold (0.05 м/с) и по wz — взводит флаг: образцы прежнего знака объявляются
осцилляцией и отвергаются. Флаг снимается, когда корпус уехал от места взвода на oscillation_reset_dist
(0.05 м), повернулся на oscillation_reset_angle (0.2 рад) или прошло oscillation_reset_time. Время по
умолчанию −1: по времени запрет не снимается.

У дверного проёма это запирает робота. HIL 10.12.2026, сеанс d3, боевая настройка, запись каждого такта DWB
(fixtures/dwb_oscillation_lock_room_exit.json — два события из шести записанных):

* на выезде из кабинета команда на малом ходу (2–5 см/с) меняет знак wz; флаг по курсу отвергает половину
  образцов «вперёд», из оставшихся лучшим выходит ход назад на 3 см/с;
* на въезде ObstacleFootprint на один такт отверг 842 образца из 860, остался ход назад.

Один такт с vx < 0 — и «вперёд» запрещён целиком, пока корпус не проедет 5 см или не повернётся на 11°.
Ехать вперёд нельзя, назад некуда: робот стоит или пятится до срыва «stuck against obstacle». За 36 этапов
челнока room_207 ↔ room_202 (сеансы d3 и d4) боевая настройка дала 47 восстановлений и 2 отказа цели.

Сброс запрета по времени — половина правки. Один он в челноке дал ноль восстановлений на 24 этапах, а на полном
маршруте 12 кабинетов — 24 на 48 этапах и качание взад-вперёд раз в 1–2 с: ничья оценок, из-за которой DWB берёт
ход назад, остаётся. Ничью решает критик PreferForward (test_dwb_prefer_forward.py); вместе с весом 3 — 48 этапов
без единого восстановления, с боевым весом 2 — 24 этапа маршрута без срыва контроллера.

Здесь не исходник Nav2, а копия его правил: исходника в репозитории нет. Копию держит запись — первый
тест сверяет её с тем, что критик отверг на самом деле, такт за тактом. Остальные показывают, что меняет
oscillation_reset_time, и что защита от настоящей осцилляции остаётся.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = Path(__file__).resolve().parent / "fixtures" / "dwb_oscillation_lock_room_exit.json"
NAV2_PARAMS = ROOT / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

RECORD = json.loads(FIXTURE.read_text(encoding="utf-8"))
SIGNS = {"-": -1.0, "0": 0.0, "+": 1.0}
CLASSES = [vx + wz for vx in "-0+" for wz in "-0+"]
FORWARD = ["+-", "+0", "++"]


class Trend:
    """Копия OscillationCritic::CommandTrend."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.sign = 0
        self.positive_only = False
        self.negative_only = False

    def update(self, velocity: float) -> bool:
        flag_set = False
        if velocity < 0.0:
            if self.sign > 0:
                self.negative_only = True
                flag_set = True
            self.sign = -1
        elif velocity > 0.0:
            if self.sign < 0:
                self.positive_only = True
                flag_set = True
            self.sign = 1
        return flag_set

    def is_oscillating(self, velocity: float) -> bool:
        return (self.positive_only and velocity < 0.0) or (self.negative_only and velocity > 0.0)

    def has_sign_flipped(self) -> bool:
        return self.positive_only or self.negative_only


class Oscillation:
    """Копия OscillationCritic: prepare, scoreTrajectory, debrief, resetAvailable. Без ROS; vy у робота нет."""

    def __init__(
        self,
        oscillation_reset_dist: float = 0.05,
        oscillation_reset_angle: float = 0.2,
        oscillation_reset_time: float = -1.0,
        x_only_threshold: float = 0.05,
    ) -> None:
        self.reset_dist = oscillation_reset_dist
        self.reset_angle = oscillation_reset_angle
        self.reset_time = oscillation_reset_time
        self.x_only_threshold = x_only_threshold
        self.x_trend = Trend()
        self.theta_trend = Trend()
        self.pose = (0.0, 0.0, 0.0)
        self.prev_stationary_pose = (0.0, 0.0, 0.0)
        self.prev_reset_time = 0.0
        self.flag_times: list[float] = []  # когда взводился флаг — для тестов, в критике такого поля нет

    def prepare(self, pose) -> None:
        self.pose = tuple(pose)

    def rejects(self, vx: float, wz: float) -> bool:
        return self.x_trend.is_oscillating(vx) or self.theta_trend.is_oscillating(wz)

    def debrief(self, vx: float, wz: float, now: float) -> None:
        flag_set = self.x_trend.update(vx)
        if self.x_only_threshold < 0.0 or abs(vx) <= self.x_only_threshold:
            flag_set |= self.theta_trend.update(wz)
        if flag_set:
            self.prev_stationary_pose = self.pose
            self.prev_reset_time = now
            self.flag_times.append(now)
        if self.x_trend.has_sign_flipped() or self.theta_trend.has_sign_flipped():
            if self._reset_available(now):
                self.x_trend.reset()
                self.theta_trend.reset()

    def _reset_available(self, now: float) -> bool:
        if self.reset_dist >= 0.0:
            x_diff = self.pose[0] - self.prev_stationary_pose[0]
            y_diff = self.pose[1] - self.prev_stationary_pose[1]
            if x_diff * x_diff + y_diff * y_diff > self.reset_dist * self.reset_dist:
                return True
        if self.reset_angle >= 0.0:
            if abs(self.pose[2] - self.prev_stationary_pose[2]) > self.reset_angle:
                return True
        if self.reset_time >= 0.0:
            if now - self.prev_reset_time > self.reset_time:
                return True
        return False


def _replay_critic(event, **params):
    """Такт как в DWB: prepare → оценка образцов по флагам прошлых тактов → debrief выбранной команды.

    Возвращает на каждый такт множество классов (знак vx, знак wz), которые копия правил отвергла бы, и саму
    копию — в ней времена, когда взводился флаг.
    """
    critic = Oscillation(**params)
    rejected_by_tick = []
    for tick in event["ticks"]:
        critic.prepare(tick["pose"])
        rejected_by_tick.append({code for code in CLASSES if critic.rejects(SIGNS[code[0]], SIGNS[code[1]])})
        critic.debrief(tick["cmd"][0], tick["cmd"][1], tick["t"])
    return rejected_by_tick, critic


def _replay(event, **params):
    return _replay_critic(event, **params)[0]


def _forward_locked(rejected) -> bool:
    return all(code in rejected for code in FORWARD)


def _first_backward_tick(event) -> int:
    return next(index for index, tick in enumerate(event["ticks"]) if tick["cmd"][0] < 0.0)


@pytest.mark.parametrize("event", RECORD["events"], ids=lambda event: event["source"].rsplit("/", 1)[-1])
def test_copy_of_rules_reproduces_what_the_critic_rejected_on_the_robot(event):
    """Копия правил с боевыми параметрами записи отвергает ровно те классы образцов, что и критик на стенде."""
    predicted = _replay(event, **RECORD["params"])

    checked = 0
    for tick, rejected in zip(event["ticks"], predicted):
        present = [code for code in CLASSES if code not in tick["absent"]]
        assert sorted(code for code in present if code in rejected) == tick["rejected"], f"такт {tick['t']}"
        checked += len(present)
    assert checked >= 500, f"сверено только {checked} классов"


@pytest.mark.parametrize("event", RECORD["events"], ids=lambda event: event["source"].rsplit("/", 1)[-1])
def test_field_settings_keep_forward_locked_because_the_body_barely_moves(event):
    """Один такт с vx < 0 — и «вперёд» запрещён до конца записи: 5 см и 11° корпус за это время не набирает."""
    ticks = event["ticks"]
    backward = _first_backward_tick(event)
    after = ticks[backward + 1 :]

    assert len(after) >= 18, "в записи должно остаться не меньше 0.9 с после хода назад"
    assert all(_forward_locked(set(tick["rejected"])) for tick in after)
    assert after[-1]["t"] - ticks[backward]["t"] >= 0.9

    # Флаг по vx взведён на такте хода назад; от позы этого такта корпус не ушёл ни на один порог сброса.
    origin = ticks[backward]["pose"]
    farthest = max(math.hypot(tick["pose"][0] - origin[0], tick["pose"][1] - origin[1]) for tick in after)
    most_turned = max(abs(tick["pose"][2] - origin[2]) for tick in after)
    assert farthest < RECORD["params"]["oscillation_reset_dist"]
    assert most_turned < RECORD["params"]["oscillation_reset_angle"]


@pytest.mark.parametrize("event", RECORD["events"], ids=lambda event: event["source"].rsplit("/", 1)[-1])
def test_half_second_reset_frees_forward_on_the_same_record(event):
    """Те же такты с oscillation_reset_time 0.5: запрет «вперёд» живёт полсекунды и снимается.

    Это ответ про записанные команды, а не про ход робота дальше: с настоящим сбросом DWB выбрал бы другие
    команды. Что робот с этой настройкой делает на самом деле — HIL, см. комментарий в nav2_params.yaml.
    """
    ticks = event["ticks"]
    backward = _first_backward_tick(event)
    field = _replay(event, **RECORD["params"])
    tuned, critic = _replay_critic(event, **{**RECORD["params"], "oscillation_reset_time": 0.5})

    # До хода назад и первые полсекунды после него настройка ничего не меняет.
    half_second = [index for index, tick in enumerate(ticks) if tick["t"] - ticks[backward]["t"] <= 0.5]
    assert all(tuned[index] == field[index] for index in half_second)

    locked = [index for index, rejected in enumerate(tuned) if _forward_locked(rejected)]
    assert locked and locked[0] == backward + 1
    # Отсчёт идёт от последнего взведённого флага: новый флаг (по vx или по курсу) переводит и позу, и время
    # сброса. В обеих записях флагов два — по курсу и по vx, в разном порядке; после хода назад — не больше двух.
    flags_after_backward = [moment for moment in critic.flag_times if moment >= ticks[backward]["t"]]
    assert 1 <= len(flags_after_backward) <= 2
    last_flag = flags_after_backward[-1]
    # Сброс — на первом такте, где прошло строго больше 0.5 с; такты на стенде идут через 0.03–0.07 с.
    assert 0.5 - 0.07 <= ticks[locked[-1]]["t"] - last_flag <= 0.5 + 0.07
    assert ticks[locked[-1]]["t"] - ticks[backward]["t"] <= 0.75
    # К концу записи «вперёд» свободен, а с боевыми параметрами — заперт.
    assert not _forward_locked(tuned[-1])
    assert _forward_locked(field[-1])


def test_heading_flag_expires_too():
    """Флаг по курсу, с которого всё началось на выезде, по времени тоже снимается.

    В записи он взведён за два такта до хода назад (wz сменил знак на ходу 4 см/с) и отвергает образцы
    wz < 0 до конца записи. С 0.5 с к концу записи его нет.
    """
    event = RECORD["events"][0]
    field = _replay(event, **RECORD["params"])
    tuned = _replay(event, **{**RECORD["params"], "oscillation_reset_time": 0.5})

    first = next(index for index, rejected in enumerate(field) if rejected)
    assert field[first] == {"+-", "0-", "--"}, "первым взведён флаг по курсу: отвергнуты образцы wz < 0"
    assert first < _first_backward_tick(event) + 1
    assert {"0-", "--"} <= field[-1]
    assert tuned[-1] == set()


def test_fast_back_and_forth_is_still_rejected():
    """Защита жива: в первые полсекунды после смены знака возврат к прежнему знаку отвергается, как и раньше.

    Корпус стоит, команда пробует vx +0.10, −0.05, и дальше каждый такт DWB хотел бы снова вперёд.
    """
    critic = Oscillation(oscillation_reset_time=0.5)
    rejected_forward = []
    commands = [0.10, -0.05] + [-0.05] * 14
    for index, vx in enumerate(commands):
        now = 0.05 * index
        critic.prepare((0.0, 0.0, 0.0))
        rejected_forward.append(critic.rejects(0.10, 0.0))
        critic.debrief(vx, 0.0, now)

    # Флаг взведён на втором такте (t = 0.05); «вперёд» отвергнут с третьего такта и пока не прошло 0.5 с.
    assert rejected_forward[:2] == [False, False]
    assert all(rejected_forward[2:12])
    assert rejected_forward[13:] == [False] * len(rejected_forward[13:])


def test_without_the_time_reset_the_same_standstill_never_recovers():
    """Та же стоянка с боевым −1: «вперёд» отвергнут до конца, сколько бы тактов ни прошло."""
    critic = Oscillation(oscillation_reset_time=-1.0)
    rejected_forward = []
    for index, vx in enumerate([0.10, -0.05] + [-0.05] * 200):
        critic.prepare((0.0, 0.0, 0.0))
        rejected_forward.append(critic.rejects(0.10, 0.0))
        critic.debrief(vx, 0.0, 0.05 * index)

    assert all(rejected_forward[2:])


def test_params_file_sets_half_a_second_and_keeps_the_critic():
    follow_path = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"][
        "FollowPath"
    ]

    assert "Oscillation" in follow_path["critics"], "критик остаётся: настройка сокращает запрет, а не убирает его"
    assert follow_path["Oscillation.oscillation_reset_time"] == pytest.approx(0.5)
    # Пороги сброса по сдвигу и повороту — умолчания Nav2; запись и копия правил сняты с ними.
    assert follow_path.get("Oscillation.oscillation_reset_dist", 0.05) == pytest.approx(
        RECORD["params"]["oscillation_reset_dist"]
    )
    assert follow_path.get("Oscillation.oscillation_reset_angle", 0.2) == pytest.approx(
        RECORD["params"]["oscillation_reset_angle"]
    )
    assert follow_path.get("Oscillation.x_only_threshold", 0.05) == pytest.approx(RECORD["params"]["x_only_threshold"])
