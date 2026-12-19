"""Видна ли узлу консоли служба робота (#5817): правило без ROS.

14.12.2026 консоль площадки шесть часов не видела ``/supervisor/execute`` при живых темах (#5772): руль с мостика
не брался, а таблица статуса была зелёной. Правило должно сказать «службы нет» быстро, но не дёргать оператора из-за
одной пропущенной проверки и не перебивать «робот не отвечает», когда робота не слышно вовсе.
"""

from __future__ import annotations

from rob_box_quest.core.service_watch import (
    MISSING_AFTER_CHECKS,
    SERVICE_MISSING,
    SERVICE_OK,
    SERVICE_UNKNOWN,
    ServiceWatch,
    ServiceWatchEvent,
)


def test_nothing_is_known_before_the_first_check() -> None:
    assert ServiceWatch().state == SERVICE_UNKNOWN


def test_visible_service_is_ok_at_once_and_makes_no_event() -> None:
    watch = ServiceWatch()
    assert watch.observe(True, True, now=10.0) is None
    assert watch.state == SERVICE_OK


def test_service_is_missing_only_after_several_checks_in_a_row() -> None:
    """Одна-две пропущенные проверки — перезапуск арбитра; три подряд — уже повод сказать оператору."""
    assert MISSING_AFTER_CHECKS == 3
    watch = ServiceWatch()
    watch.observe(True, True, now=0.0)

    assert watch.observe(False, True, now=1.0) is None
    assert watch.state == SERVICE_OK
    assert watch.observe(False, True, now=2.0) is None
    assert watch.state == SERVICE_OK

    event = watch.observe(False, True, now=3.0)
    assert event == ServiceWatchEvent("lost", 2.0)
    assert watch.state == SERVICE_MISSING


def test_a_visible_check_restarts_the_count() -> None:
    watch = ServiceWatch()
    watch.observe(False, True, now=1.0)
    watch.observe(False, True, now=2.0)
    watch.observe(True, True, now=3.0)
    assert watch.observe(False, True, now=4.0) is None
    assert watch.observe(False, True, now=5.0) is None
    assert watch.state == SERVICE_OK


def test_loss_is_reported_once_and_the_return_says_how_long_it_lasted() -> None:
    watch = ServiceWatch()
    watch.observe(False, True, now=100.0)
    watch.observe(False, True, now=101.0)
    assert watch.observe(False, True, now=102.0) is not None
    # Служба всё ещё не видна: состояние держится, повторных событий нет.
    assert watch.observe(False, True, now=103.0) is None
    assert watch.observe(False, True, now=400.0) is None
    assert watch.state == SERVICE_MISSING

    event = watch.observe(True, True, now=401.5)
    assert event == ServiceWatchEvent("restored", 301.5)
    assert watch.state == SERVICE_OK
    # Вернулась — и тоже один раз.
    assert watch.observe(True, True, now=402.5) is None


def test_silent_robot_is_unknown_not_missing() -> None:
    """Робота не слышно: об этом говорит «робот не отвечает» (#5621), служба тут ни при чём."""
    watch = ServiceWatch()
    for second in range(10):
        assert watch.observe(False, False, now=float(second)) is None
    assert watch.state == SERVICE_UNKNOWN


def test_count_starts_again_after_the_robot_was_silent() -> None:
    """Робот замолчал посреди счёта и вернулся: «не видна» считается заново, а не добирает старое."""
    watch = ServiceWatch()
    watch.observe(False, True, now=0.0)
    watch.observe(False, True, now=1.0)
    watch.observe(False, False, now=2.0)
    assert watch.state == SERVICE_UNKNOWN

    assert watch.observe(False, True, now=3.0) is None
    assert watch.observe(False, True, now=4.0) is None
    event = watch.observe(False, True, now=5.0)
    assert event == ServiceWatchEvent("lost", 2.0)


def test_silence_after_a_loss_is_not_a_return() -> None:
    """Служба пропала, потом пропал и робот: «вернулась» писать нельзя — она не возвращалась."""
    watch = ServiceWatch()
    for second in range(3):
        watch.observe(False, True, now=float(second))
    assert watch.state == SERVICE_MISSING

    assert watch.observe(False, False, now=3.0) is None
    assert watch.state == SERVICE_UNKNOWN
    # Робот снова слышен, служба видна: потери в этом отрезке не было — и события нет.
    assert watch.observe(True, True, now=4.0) is None
    assert watch.state == SERVICE_OK


def test_no_way_to_ask_is_unknown() -> None:
    """Клиента службы нет (пакет сообщений не собран) или граф не ответил: знания нет."""
    watch = ServiceWatch()
    watch.observe(True, True, now=0.0)
    assert watch.observe(None, True, now=1.0) is None
    assert watch.state == SERVICE_UNKNOWN


def test_grace_is_a_setting() -> None:
    watch = ServiceWatch(missing_after_checks=1)
    assert watch.observe(False, True, now=7.0) == ServiceWatchEvent("lost", 0.0)
    # Меньше одной проверки не бывает.
    assert ServiceWatch(missing_after_checks=0).observe(False, True, now=0.0) == ServiceWatchEvent("lost", 0.0)
