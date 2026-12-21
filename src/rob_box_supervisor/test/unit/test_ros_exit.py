"""Остановка узлов Sound Pi вне голоса без трассы (supervisor, arbiter, telegram): ``shutdown_rclpy`` в ``main``.

Журнал робота на каждой выкатке (16.12.2026 22:18Z, 17.12 00:35:05Z): ``supervisor_node``, ``arbiter_node`` и
``telegram_node`` падали на ``rclpy.shutdown()`` / ``try_shutdown()`` с ``RCLError: failed to shutdown:
rcl_shutdown already called`` - контекст уже закрыл обработчик SIGINT (тот же разбег, что у узлов голоса, #6050).

Узлы под проверкой - все ``main`` двух пакетов с ``rclpy.init``, не перечнем: новый узел попадает под проверку сам (в
голосе и восприятии перечень пропустил узлы 17.12, журнал 18.12).

Lyrical (#6302), проба хода 20.12.2026: ``supervisor_node`` на одном процессоре падал с SIGSEGV на 8 остановках из 22 -
поток сигналов rclpy дочитывал список guard condition'ов, который главный поток уже освободил в
``executor.shutdown()``. Узел, который сам останавливает исполнитель, первой строкой ``finally`` зовёт
``quiet_signals``; с правкой те же 22 остановки - без падений.
"""

import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_supervisor.ros_exit import ALREADY_SHUT_DOWN, QUIET_ATTEMPTS, quiet_signals, shutdown_rclpy

SRC = Path(__file__).resolve().parents[3]
#: Пакеты, чьи узлы закрывают rclpy помощником ``rob_box_supervisor.ros_exit``.
PACKAGES = ("rob_box_supervisor", "rob_box_telegram")
#: Узлы на 18.12.2026 - проверка, что поиск их видит (сам перечень под проверкой собирается поиском).
KNOWN = {
    "rob_box_supervisor/rob_box_supervisor/supervisor_node.py",
    "rob_box_supervisor/rob_box_supervisor/arbiter_node.py",
    "rob_box_telegram/rob_box_telegram/telegram_node.py",
}


def _main(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return next((node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main"), None)


def _starts_rclpy(main) -> bool:
    return any(
        isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
        and c.func.value.id == "rclpy" and c.func.attr == "init"
        for c in ast.walk(main)
    )


MAINS = tuple(
    path.relative_to(SRC).as_posix()
    for package in PACKAGES
    for path in sorted((SRC / package / package).rglob("*.py"))
    if (main := _main(path)) is not None and _starts_rclpy(main)
)


class _Rclpy:
    def __init__(self, error=None):
        self.error, self.calls = error, 0

    def try_shutdown(self):
        self.calls += 1
        if self.error is not None:
            raise self.error


class _Signals:
    """Подставной модуль ``signal``: пишет вызовы в общий журнал; ``pending`` раз вместо смены обработчика поднимает
    ``KeyboardInterrupt`` - так ``signal.signal`` отдаёт SIGINT, пришедший до заглушки."""

    SIGINT, SIG_IGN = "SIGINT", "SIG_IGN"

    def __init__(self, journal, pending=0):
        self.journal, self.pending = journal, pending

    def signal(self, number, handler):
        if self.pending:
            self.pending -= 1
            raise KeyboardInterrupt
        self.journal.append(("signal", number, handler))


def _rclpy_with_signal_thread(journal, error=None):
    def uninstall_signal_handlers():
        journal.append("uninstall")
        if error is not None:
            raise error

    return SimpleNamespace(signals=SimpleNamespace(uninstall_signal_handlers=uninstall_signal_handlers))


def test_quiet_signals_waits_for_the_signal_thread_and_then_ignores_sigint():
    journal = []
    quiet_signals(_rclpy_with_signal_thread(journal), _Signals(journal))
    assert journal == ["uninstall", ("signal", "SIGINT", "SIG_IGN")]


def test_quiet_signals_repeats_itself_when_a_pending_sigint_interrupts_it():
    """Второй SIGINT пришёл раньше заглушки: ``signal.signal`` поднял ``KeyboardInterrupt`` и обработчик не сменил."""
    journal = []
    quiet_signals(_rclpy_with_signal_thread(journal), _Signals(journal, pending=1))
    assert journal == ["uninstall", "uninstall", ("signal", "SIGINT", "SIG_IGN")]


def test_quiet_signals_lets_the_node_go_on_when_sigint_keeps_coming():
    journal = []
    quiet_signals(_rclpy_with_signal_thread(journal), _Signals(journal, pending=QUIET_ATTEMPTS))
    assert journal == ["uninstall"] * QUIET_ATTEMPTS, "разбор узла идёт дальше, исключение наружу не летит"


def test_quiet_signals_does_not_hide_other_failures():
    journal = []
    with pytest.raises(RuntimeError, match="sem_destroy"):
        quiet_signals(_rclpy_with_signal_thread(journal, RuntimeError("sem_destroy failed")), _Signals(journal))
    assert journal == ["uninstall"]


def test_the_context_closed_by_the_signal_handler_is_a_normal_stop():
    raced = _Rclpy(RuntimeError(f"failed to shutdown: {ALREADY_SHUT_DOWN} on the given context"))
    shutdown_rclpy(raced)
    assert raced.calls == 1


def test_an_open_context_is_closed_and_other_failures_still_fly():
    calm = _Rclpy()
    shutdown_rclpy(calm)
    assert calm.calls == 1
    with pytest.raises(RuntimeError, match="rmw_shutdown failed"):
        shutdown_rclpy(_Rclpy(RuntimeError("failed to shutdown: rmw_shutdown failed")))


def test_the_search_sees_every_known_node():
    assert KNOWN <= set(MAINS)


@pytest.mark.parametrize("relative", MAINS)
def test_main_closes_rclpy_only_through_the_helper(relative):
    main = _main(SRC / relative)
    calls = [c for c in ast.walk(main) if isinstance(c, ast.Call)]
    direct = [c for c in calls if isinstance(c.func, ast.Attribute) and isinstance(c.func.value, ast.Name)
              and c.func.value.id == "rclpy" and c.func.attr in ("shutdown", "try_shutdown")]
    assert direct == [], "прямой rclpy.shutdown / try_shutdown гонку с обработчиком SIGINT не закрывает"
    assert sum(isinstance(c.func, ast.Name) and c.func.id == "shutdown_rclpy" for c in calls) == 1


def _own_executors(main) -> set:
    """Имена переменных ``main``, которым присвоен исполнитель rclpy (``…Executor(…)``)."""
    names = set()
    for node in ast.walk(main):
        if not isinstance(node, ast.Assign) or not isinstance(node.value, ast.Call):
            continue
        func = node.value.func
        called = func.attr if isinstance(func, ast.Attribute) else getattr(func, "id", "")
        if called.endswith("Executor"):
            names.update(target.id for target in node.targets if isinstance(target, ast.Name))
    return names


def _stops_executor(statements, executors) -> bool:
    return any(
        isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and c.func.attr == "shutdown"
        and isinstance(c.func.value, ast.Name) and c.func.value.id in executors
        for statement in statements for c in ast.walk(statement)
    )


def _is_quiet_signals(statement) -> bool:
    call = statement.value if isinstance(statement, ast.Expr) else None
    return (
        isinstance(call, ast.Call) and isinstance(call.func, ast.Name) and call.func.id == "quiet_signals"
        and [getattr(arg, "id", None) for arg in call.args] == ["rclpy"]
    )


def test_the_supervisor_stops_its_own_executor():
    """Опора сторожа ниже: без этого узла он проверял бы пустоту."""
    main = _main(SRC / "rob_box_supervisor/rob_box_supervisor/supervisor_node.py")
    finals = [t.finalbody for t in ast.walk(main) if isinstance(t, ast.Try) and t.finalbody]
    assert any(_stops_executor(final, _own_executors(main)) for final in finals)


@pytest.mark.parametrize("relative", MAINS)
def test_the_signal_thread_is_joined_before_the_executor_is_torn_down(relative):
    """``executor.shutdown()`` разрушает guard condition, который поток сигналов rclpy ещё читает: SIGSEGV на остановке
    (Lyrical, #6302). Первой строкой того же ``finally`` - ``quiet_signals(rclpy)``."""
    main = _main(SRC / relative)
    executors = _own_executors(main)
    for final in (t.finalbody for t in ast.walk(main) if isinstance(t, ast.Try) and t.finalbody):
        if _stops_executor(final, executors):
            assert _is_quiet_signals(final[0]), "до executor.shutdown() поток сигналов rclpy надо остановить"
