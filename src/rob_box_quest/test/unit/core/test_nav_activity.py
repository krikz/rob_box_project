"""Куда робот едет на самом деле: состояние целей Nav2 → событие nav_activity для «ГОЛОВЫ» (замечание владельца 18.12)."""

from __future__ import annotations

from types import SimpleNamespace as NS

from rob_box_quest.core import nav_activity as na

GOAL_A = bytes(range(16))
GOAL_B = bytes(range(16, 32))
HALL = {"name": "холл", "x": 0.0, "y": 0.0, "yaw": 0.0}
CANTEEN = {"name": "столовая", "x": 6.0, "y": -2.4, "yaw": -1.5}


def _status(*entries: tuple[bytes, int]) -> NS:
    return NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=list(goal))), status=code) for goal, code in entries])


def _feedback(goal: bytes, distance: float, recoveries: int = 0) -> NS:
    return NS(goal_id=NS(uuid=list(goal)), feedback=NS(distance_remaining=distance, number_of_recoveries=recoveries))


def _plan(x: float, y: float, frame: str = "map") -> NS:
    poses = [NS(pose=NS(position=NS(x=3.0, y=1.0))), NS(pose=NS(position=NS(x=x, y=y)))]
    return NS(header=NS(frame_id=frame), poses=poses)


class _Box:
    def __init__(self, points: list[dict] | None = None) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.clock = 1000.0
        self.points = [HALL, CANTEEN] if points is None else points
        self.relay = na.NavActivityRelay(self.sent.append, self.warnings.append, lambda: self.points, now=lambda: self.clock)


def test_no_goal_no_events() -> None:
    box = _Box()
    box.relay.on_timer()
    box.relay.on_status(_status((GOAL_A, 4)))  # закончилась до нас — не в работе
    box.relay.on_timer()
    assert box.sent == []


def test_goal_from_any_source_named_by_plan_end_with_distance() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    assert box.sent[-1] == {"type": "nav_activity", "active": True, "age_s": 0.0, "ts_ms": 1_000_000}
    box.clock += 0.2
    box.relay.on_plan(_plan(6.1, -2.3))
    box.relay.on_feedback(_feedback(GOAL_A, 8.04, recoveries=1))
    box.clock += 1.0
    box.relay.on_timer()
    event = box.sent[-1]
    assert event["active"] and event["target"] == "столовая"
    assert (event["x"], event["y"], event["distance_m"], event["recoveries"]) == (6.1, -2.3, 8.0, 1)
    assert event["age_s"] == 1.2


def test_heartbeat_once_a_second_while_active() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 1)))
    sent = len(box.sent)
    box.clock += 0.5
    box.relay.on_timer()
    assert len(box.sent) == sent  # то же самое раньше секунды — не повторяем
    box.clock += 0.6
    box.relay.on_timer()
    assert len(box.sent) == sent + 1  # пора: «сколько идёт» на экране не стоит


def test_feedback_of_another_goal_and_stale_feedback_are_not_shown() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    box.relay.on_plan(_plan(6.1, -2.3))
    box.relay.on_feedback(_feedback(GOAL_B, 3.0))
    assert "distance_m" not in box.relay.state()
    box.relay.on_feedback(_feedback(GOAL_A, 3.0))
    assert box.relay.state()["distance_m"] == 3.0
    box.clock += na.FEEDBACK_STALE_S + 0.1
    assert "distance_m" not in box.relay.state()


def test_newest_of_several_goals_and_one_off_event_when_done() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2), (GOAL_B, 1)))
    box.relay.on_plan(_plan(6.1, -2.3))
    box.relay.on_feedback(_feedback(GOAL_B, 2.5))
    assert box.relay.state()["distance_m"] == 2.5
    box.relay.on_status(_status((GOAL_A, 5), (GOAL_B, 4)))
    assert box.sent[-1] == {"type": "nav_activity", "active": False, "ts_ms": 1_000_000}
    count = len(box.sent)
    box.clock += 3.0
    box.relay.on_timer()
    box.relay.on_status(_status((GOAL_B, 4)))
    assert len(box.sent) == count  # «целей нет» — одним событием


def test_plan_of_previous_goal_or_not_in_map_gives_no_name() -> None:
    box = _Box()
    box.relay.on_plan(_plan(0.1, 0.1))
    box.clock += na.PLAN_SLACK_S + 1.0
    box.relay.on_status(_status((GOAL_A, 2)))
    assert "target" not in box.relay.state()  # путь от прошлой цели
    box.relay.on_plan(_plan(0.1, 0.1, frame="odom"))
    assert "target" not in box.relay.state()
    box.relay.on_plan(_plan(0.2, 0.1))
    assert box.relay.state()["target"] == "холл"


def test_far_from_any_waypoint_point_without_name() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    box.relay.on_plan(_plan(3.0, 3.0))
    state = box.relay.state()
    assert state["target"] is None and (state["x"], state["y"]) == (3.0, 3.0)
    assert na.nearest_waypoint(0.7, 0.0, [HALL, CANTEEN]) == "холл"
    assert na.nearest_waypoint(0.8, 0.0, [HALL, CANTEEN]) is None
    assert na.nearest_waypoint(0.0, 0.0, [{"name": "", "x": 0, "y": 0}, {"x": 0, "y": 0}]) is None


def test_goal_ids_and_garbage() -> None:
    assert na.active_goals(_status((GOAL_A, 2), (GOAL_A, 1), (GOAL_B, 6))) == [GOAL_A.hex()]
    assert na.active_goals(NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=[1, 2])), status=2)])) == []
    assert na.active_goals(NS()) == []
    assert na.goal_key(None) is None


def test_broadcast_failure_is_logged_not_raised() -> None:
    box = _Box()

    def broken(_event: dict) -> None:
        raise RuntimeError("сокет закрыт")

    box.relay._broadcast = broken
    box.relay.on_status(_status((GOAL_A, 2)))
    assert box.warnings and "nav_activity не разослан" in box.warnings[-1]


class _Node:
    def __init__(self) -> None:
        self.subscriptions: list[tuple] = []
        self.warnings: list[str] = []

    def create_subscription(self, msg_type, topic, callback, qos):  # noqa: ANN001
        self.subscriptions.append((topic, callback, qos))
        return topic

    def get_logger(self) -> NS:
        return NS(warning=self.warnings.append)


def test_subscriptions_on_nav2_topics_or_a_warning_without_ros() -> None:
    node = _Node()
    relay = _Box().relay
    subs = na.subscribe_nav_activity(node, relay)
    if subs:
        assert [topic for topic, _cb, _qos in node.subscriptions] == [na.STATUS_TOPIC, na.FEEDBACK_TOPIC, na.PLAN_TOPIC]
    else:
        assert node.warnings and "без подписок на Nav2" in node.warnings[-1]


def test_console_goal_is_marked_source_console() -> None:
    """Цель консоли (план мостика, руль автопилоту) — «с пульта» на «ГОЛОВЕ»: ``source: console`` (разбор bridgeqa 18.12)."""
    box = _Box()
    own: dict[str, str | None] = {"goal": GOAL_A.hex()}
    box.relay.own_goal = lambda: own["goal"]
    box.relay.on_status(_status((GOAL_A, 2)))
    assert box.sent[-1]["source"] == "console"
    box.relay.on_status(_status((GOAL_A, 5), (GOAL_B, 2)))  # чужая цель вытеснила нашу
    assert "source" not in box.sent[-1]
    own["goal"] = None
    assert "source" not in box.relay.state()


def test_approach_of_console_docking_is_marked_source_console() -> None:
    """Плитка «СТАНЦИЯ» (#6302): подъезд к станции — цель Nav2 сервера стыковки; пока идёт стыковка консоли — «с пульта»."""
    box = _Box()
    docking = {"active": True}
    box.relay.console_docking = lambda: docking["active"]
    box.relay.on_status(_status((GOAL_B, 2)))
    assert box.sent[-1]["source"] == "console"
    docking["active"] = False
    assert "source" not in box.relay.state()


def test_without_console_bridge_no_source() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    assert box.relay.own_goal is None and "source" not in box.sent[-1]


def test_first_feedback_before_the_new_plan_is_not_shown() -> None:
    """Стенд 18.12.2026: на первой секунде новой цели Nav2 считал остаток по прошлому пути — «0,2 м», потом 17,2 м."""
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    box.relay.on_feedback(_feedback(GOAL_A, 0.2))
    assert "distance_m" not in box.relay.state()
    box.clock += 0.8
    box.relay.on_plan(_plan(0.1, 0.0))
    assert "distance_m" not in box.relay.state(), "обратная связь старше пути этой цели"
    box.clock += 0.1
    box.relay.on_feedback(_feedback(GOAL_A, 17.2))
    assert box.relay.state()["distance_m"] == 17.2


def test_without_plan_topic_distance_shows_after_settle_time() -> None:
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    box.clock += na.FEEDBACK_SETTLE_S - 0.1
    box.relay.on_feedback(_feedback(GOAL_A, 9.0))
    assert "distance_m" not in box.relay.state()
    box.clock += 0.2
    box.relay.on_feedback(_feedback(GOAL_A, 8.9))
    assert box.relay.state()["distance_m"] == 8.9


def test_zero_distance_during_recovery_means_no_path() -> None:
    """Во время выручки Nav2 шлёт остаток 0 — это «пути нет», а не «доехал» (стенд 18.12.2026: «деканат · 0,0 м»)."""
    box = _Box()
    box.relay.on_status(_status((GOAL_A, 2)))
    box.relay.on_plan(_plan(6.1, -2.3))
    box.relay.on_feedback(_feedback(GOAL_A, 0.0, recoveries=1))
    state = box.relay.state()
    assert "distance_m" not in state and state["recoveries"] == 1
