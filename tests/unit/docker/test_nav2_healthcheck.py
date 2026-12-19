"""#5043: healthcheck nav2 спрашивает lifecycle, а не pgrep bt_navigator.
#5060: префикс zenoh в stdout не должен красить active в unhealthy.
#5150: три CLI подряд не влезают в docker Timeout 10 с и жгут ядра. Проба —
процесс rclpy на три узла, общий дедлайн короче bond-ориентира 4 с. Timeout
решением Шифу 23.11 не поднимается.
#5242: узел rclpy на каждую проверку — 215 короткоживущих сессий zenoh в час,
от них росли роутеры. Узлы спрашивает сторож (один узел на всю жизнь
контейнера) и пишет итог в файл; healthcheck файл только читает.

Гард держит compose, юнит гоняет скрипты с подменным rclpy в PYTHONPATH.
Живой nav2 здесь не спрашивается.
"""

from __future__ import annotations

import os
import stat
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
COMPOSE = REPO / "docker" / "main" / "docker-compose.yaml"
SCRIPT = REPO / "docker" / "main" / "scripts" / "nav2" / "healthcheck.sh"
PROBE_DIR = REPO / "docker" / "main" / "scripts" / "nav2"
PROBE = PROBE_DIR / "lifecycle_probe.py"
START = PROBE_DIR / "start_nav2_direct.sh"
DOCKERFILE = REPO / "docker" / "main" / "nav2" / "Dockerfile"
WORKFLOW = REPO / ".github" / "workflows" / "L-Deploy and Verify.yml"

NODES = ("controller_server", "planner_server", "bt_navigator")

sys.path.insert(0, str(PROBE_DIR))
import lifecycle_probe  # noqa: E402
from healthcheck_budget import (  # noqa: E402
    BOND_TIMEOUT_S,
    DEPLOY_CONFIRM_INTERVAL_S,
    DOCKER_INTERVAL_S,
    DOCKER_RETRIES,
    DOCKER_START_PERIOD_S,
    DOCKER_TIMEOUT_S,
    PROBE_DEADLINE_S,
    STATE_PATH,
    STATE_STALE_AFTER_S,
    WATCH_PERIOD_S,
    WATCH_RESPAWN_PAUSE_S,
    WATCH_SILENT_RESET_MAX_S,
    WATCH_SILENT_RESET_S,
    budget_holds,
)
from lifecycle_probe import (  # noqa: E402
    check_state,
    collect_states,
    next_reset_pause,
    read_state,
    silent,
    supervise,
    verdict,
    watch,
    write_state,
)


def _nav2_healthcheck() -> dict:
    compose = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))
    hc = compose["services"]["nav2"]["healthcheck"]
    assert isinstance(hc, dict), hc
    return hc


def _test_command(hc: dict) -> str:
    test = hc["test"]
    assert test[0] == "CMD-SHELL", test
    assert len(test) == 2, test
    return test[1]


def test_compose_healthcheck_is_lifecycle_script_not_pgrep():
    hc = _nav2_healthcheck()
    command = _test_command(hc)
    assert "pgrep" not in command, command
    assert "/scripts/healthcheck.sh" in command, command
    # #5150: числа из healthcheck_budget.py. Timeout Шифу не поднимает.
    assert hc["interval"] == f"{DOCKER_INTERVAL_S}s"
    assert hc["timeout"] == f"{DOCKER_TIMEOUT_S}s"
    assert hc["retries"] == DOCKER_RETRIES
    # Зависание configure наблюдали 176 с; 60 с start_period кончался раньше.
    period = hc["start_period"]
    assert period == f"{DOCKER_START_PERIOD_S}s"


def test_dockerfile_healthcheck_matches_budget():
    # Образ собирается редко, но HEALTHCHECK не должен расходиться с compose:
    # пока compose-блок жив, образный не исполняется, после удаления — да.
    text = DOCKERFILE.read_text(encoding="utf-8")
    assert f"--interval={DOCKER_INTERVAL_S}s" in text
    assert f"--timeout={DOCKER_TIMEOUT_S}s" in text
    assert f"--start-period={DOCKER_START_PERIOD_S}s" in text
    assert "bash /scripts/healthcheck.sh" in text
    assert "node list" not in text


def test_deploy_gate_waits_budget_interval():
    # Пауза гейта Main Pi равна Interval: Timeout не поднимаем, ждать дольше
    # одной пробы гейту незачем. Число — из модуля, не из текста workflow.
    text = WORKFLOW.read_text(encoding="utf-8")
    assert f"CONFIRM_INTERVAL={DEPLOY_CONFIRM_INTERVAL_S} \\" in text
    assert DEPLOY_CONFIRM_INTERVAL_S == DOCKER_INTERVAL_S


def test_budget_numbers_come_from_measurement():
    # 3.0 < 4.0 (ориентир bond) и 3.0 < 10 (Timeout, который не поднимаем).
    # 1.5 с замера одного процесса укладывается в дедлайн с запасом.
    assert budget_holds()
    assert PROBE_DEADLINE_S < BOND_TIMEOUT_S
    assert PROBE_DEADLINE_S < DOCKER_TIMEOUT_S == 10
    assert BOND_TIMEOUT_S == 4.0


def test_watch_budget_keeps_state_fresh_for_every_check():
    # #5242. Опросы сторожа не накладываются: период больше дедлайна.
    assert PROBE_DEADLINE_S < WATCH_PERIOD_S
    # Худший возраст живой записи — период + дедлайн. Порог устаревания больше
    # него (иначе живой сторож красил бы healthcheck) и не больше Interval
    # docker (иначе мёртвого сторожа проверка пропустила бы).
    assert WATCH_PERIOD_S + PROBE_DEADLINE_S < STATE_STALE_AFTER_S <= DOCKER_INTERVAL_S
    # Новая сессия при молчании — не чаще раза в минуту и с потолком паузы:
    # лежащий nav2 не возвращает болтанку графа.
    assert WATCH_SILENT_RESET_S >= 60.0
    assert WATCH_SILENT_RESET_MAX_S >= 10 * WATCH_SILENT_RESET_S
    assert 0 < WATCH_RESPAWN_PAUSE_S <= STATE_STALE_AFTER_S
    # tmpfs контейнера: запись раз в 5 с не идёт на SD-карту и не переживает контейнер.
    assert STATE_PATH.startswith("/dev/shm/")


def test_script_is_executable_in_git():
    out = subprocess.run(
        ["git", "ls-files", "-s", "docker/main/scripts/nav2/healthcheck.sh"],
        cwd=REPO,
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    assert out.strip(), "healthcheck.sh не в git"
    mode = out.split()[0]
    assert mode == "100755", f"git mode {mode}, нужен 100755 (Permission denied на роботе)"
    assert SCRIPT.stat().st_mode & stat.S_IXUSR


def test_probe_imports_only_stdlib_and_ros():
    # /scripts — bind-mount с репо. Пакет вне каталога до робота не доедет.
    text = (PROBE_DIR / "lifecycle_probe.py").read_text(encoding="utf-8")
    for forbidden in ("rob_box_", "import yaml", "import requests"):
        assert forbidden not in text, forbidden


# --- подменный rclpy: один узел, три сервиса, без живого nav2 ---------------


def _fake_rclpy(
    directory: Path,
    answers: dict[str, str | None],
    hang: set[str] | None = None,
) -> None:
    """Пакет ``rclpy`` и ``lifecycle_msgs``, которые читает probe.

    ``answers[node] is None`` — сервис не появляется (узел недоступен).
    ``node in hang`` — сервис виден, но ответ не приходит никогда.
    """
    hang = hang or set()
    encoded = ", ".join(repr(node) + ": " + repr(state) for node, state in answers.items())
    hanging = ", ".join(repr(node) for node in hang)
    pkg = directory / "rclpy"
    pkg.mkdir()
    (pkg / "__init__.py").write_text(
        textwrap.dedent(
            f"""\
            ANSWERS = {{{encoded}}}
            HANG = {{{hanging}}}
            CALLS = []
            OPEN = []

            def init(*_a, **_k):
                # Как настоящий rclpy: второй init без shutdown — ошибка.
                if OPEN:
                    raise RuntimeError("Context.init() must only be called once")
                OPEN.append(1)

            def shutdown(*_a, **_k):
                if not OPEN:
                    raise RuntimeError("Context must be initialized before it can be shutdown")
                OPEN.clear()

            def create_node(_name):
                return _Node()

            def spin_once(_node, timeout_sec=0.0):
                return None

            def spin_until_future_complete(_node, future, timeout_sec=0.0):
                CALLS.append(timeout_sec)
                if future.node_name in HANG:
                    return None
                future.done_ = True

            class _Node:
                def create_client(self, _srv, service):
                    return _Client(service)

                def destroy_node(self):
                    return None

            class _Client:
                def __init__(self, service):
                    self.node_name = service.split("/")[1]

                def service_is_ready(self):
                    return ANSWERS.get(self.node_name) is not None

                def call_async(self, _request):
                    return _Future(self.node_name)

            class _Future:
                def __init__(self, node_name):
                    self.node_name = node_name
                    self.done_ = False

                def done(self):
                    return self.done_

                def result(self):
                    label = ANSWERS[self.node_name]
                    return _Result(label)

            class _Result:
                def __init__(self, label):
                    self.current_state = _State(label)

            class _State:
                def __init__(self, label):
                    self.label = label
            """
        ),
        encoding="utf-8",
    )
    lifecycle = directory / "lifecycle_msgs"
    lifecycle.mkdir()
    (lifecycle / "__init__.py").write_text("", encoding="utf-8")
    (lifecycle / "srv.py").write_text(
        "class GetState:\n    class Request:\n        pass\n",
        encoding="utf-8",
    )


def _poisoned_rclpy(directory: Path) -> None:
    """``rclpy``, импорт которого падает: healthcheck обязан обойтись без него."""
    pkg = directory / "rclpy"
    pkg.mkdir()
    (pkg / "__init__.py").write_text('raise RuntimeError("nav2 healthcheck must not import rclpy")\n', encoding="utf-8")


def _env(fake: Path, state: Path, **extra: str) -> dict[str, str]:
    env = os.environ.copy()
    # Только подмена: настоящий ROS из окружения CI сюда не попадает.
    env["PYTHONPATH"] = str(fake)
    env["NAV2_HEALTH_STATE"] = str(state)
    env.update(extra)
    return env


def _watch_once(fake: Path, state: Path) -> subprocess.CompletedProcess[str]:
    """Один опрос сторожа отдельным процессом — как на роботе, только с выходом после первого круга."""
    return subprocess.run(
        [sys.executable, str(PROBE), "--watch"],
        capture_output=True,
        text=True,
        env=_env(fake, state, NAV2_HEALTH_WATCH_CYCLES="1"),
        timeout=30,
    )


def _check(fake: Path, state: Path) -> subprocess.CompletedProcess[str]:
    """Сам healthcheck контейнера: ``bash healthcheck.sh``."""
    return subprocess.run(
        ["bash", str(SCRIPT)],
        capture_output=True,
        text=True,
        env=_env(fake, state),
        timeout=20,
    )


def _fake_dir(tmp_path: Path) -> Path:
    fake = tmp_path / "fake_ros"
    fake.mkdir()
    return fake


def test_all_active_is_green(tmp_path):
    # Приёмка, случай 1 (mock, не живой робот): сторож спросил, три active → healthcheck 0, stderr пуст.
    fake = _fake_dir(tmp_path)
    state = tmp_path / "state.json"
    _fake_rclpy(fake, {node: "active" for node in NODES})
    watched = _watch_once(fake, state)
    assert watched.returncode == 0, watched.stderr
    proc = _check(fake, state)
    assert proc.returncode == 0, proc.stderr
    assert proc.stderr == ""


def test_one_inactive_is_red_with_reason(tmp_path):
    # Приёмка, случай 2: один узел не active → не 0 и внятная причина в stderr healthcheck.
    fake = _fake_dir(tmp_path)
    state = tmp_path / "state.json"
    answers = {node: "active" for node in NODES}
    answers["controller_server"] = "inactive"
    _fake_rclpy(fake, answers)
    assert _watch_once(fake, state).returncode == 0
    proc = _check(fake, state)
    assert proc.returncode == 1, proc.stderr
    assert "/controller_server" in proc.stderr
    assert "inactive" in proc.stderr
    assert "want active" in proc.stderr


def test_unavailable_node_is_red(tmp_path):
    # Узел недоступен: сервис не появляется → не 0, причина «no answer».
    fake = _fake_dir(tmp_path)
    state = tmp_path / "state.json"
    answers: dict[str, str | None] = {node: "active" for node in NODES}
    answers["planner_server"] = None
    _fake_rclpy(fake, answers)
    assert _watch_once(fake, state).returncode == 0
    proc = _check(fake, state)
    assert proc.returncode == 1, proc.stderr
    assert "/planner_server" in proc.stderr
    assert "no answer" in proc.stderr


def test_hung_call_is_red(tmp_path):
    # Сервис виден, а ответа нет: сторож не ждёт дольше дедлайна и пишет «no answer».
    fake = _fake_dir(tmp_path)
    state = tmp_path / "state.json"
    _fake_rclpy(fake, {node: "active" for node in NODES}, hang={"bt_navigator"})
    assert _watch_once(fake, state).returncode == 0
    proc = _check(fake, state)
    assert proc.returncode == 1, proc.stderr
    assert "/bt_navigator" in proc.stderr
    assert "no answer" in proc.stderr


def test_healthcheck_without_watcher_state_is_red(tmp_path):
    # Сторож не запускался (или контейнер поднят старым стартовым скриптом): зелёного «по умолчанию» нет.
    fake = _fake_dir(tmp_path)
    proc = _check(fake, tmp_path / "state.json")
    assert proc.returncode == 1
    assert "no lifecycle watch state" in proc.stderr
    assert "restart the nav2 container" in proc.stderr


def test_healthcheck_with_stale_state_is_red(tmp_path):
    # Сторож умер после зелёной записи: старый зелёный — ложь. Запись старше порога → красный.
    fake = _fake_dir(tmp_path)
    state = tmp_path / "state.json"
    write_state(str(state), 0, "", time.monotonic() - STATE_STALE_AFTER_S - 5.0)
    proc = _check(fake, state)
    assert proc.returncode == 1
    assert "old" in proc.stderr
    assert "stuck or dead" in proc.stderr


def test_healthcheck_reads_file_without_ros(tmp_path):
    # #5242: healthcheck не создаёт узел. Подмена rclpy падает на импорте — проверка её не трогает.
    fake = _fake_dir(tmp_path)
    _poisoned_rclpy(fake)
    state = tmp_path / "state.json"
    write_state(str(state), 0, "", time.monotonic())
    started = time.monotonic()
    proc = _check(fake, state)
    elapsed = time.monotonic() - started
    assert proc.returncode == 0, proc.stderr
    assert proc.stderr == ""
    assert elapsed < DOCKER_TIMEOUT_S, elapsed
    text = SCRIPT.read_text(encoding="utf-8")
    code = [line for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#")]
    for forbidden in ("source ", "ros2 ", "rclpy", "setup.bash"):
        assert not any(forbidden in line for line in code), forbidden
    assert any('lifecycle_probe.py" --check' in line for line in code), code


def test_check_mode_never_imports_ros_modules():
    # Тот же запрет на уровне файла: rclpy и lifecycle_msgs импортируются только внутри сессии сторожа.
    lines = PROBE.read_text(encoding="utf-8").splitlines()
    top_level = [line for line in lines if line.startswith(("import ", "from "))]
    assert not any("rclpy" in line or "lifecycle_msgs" in line for line in top_level), top_level


def test_watch_failure_is_reported(tmp_path):
    # rclpy не импортируется — причина в stderr и ненулевой код: обвязка поднимет сторожа снова.
    fake = _fake_dir(tmp_path)
    proc = _watch_once(fake, tmp_path / "state.json")
    assert proc.returncode == 1
    assert "nav2 lifecycle watch: failed" in proc.stderr
    assert not (tmp_path / "state.json").exists()


def test_manual_probe_still_works(tmp_path):
    # Разовая проба осталась для рук: без флага — прежний вердикт кодом выхода.
    fake = _fake_dir(tmp_path)
    _fake_rclpy(fake, {node: "active" for node in NODES})
    env = _env(fake, tmp_path / "state.json")
    proc = subprocess.run([sys.executable, str(PROBE)], capture_output=True, text=True, env=env, timeout=30)
    assert proc.returncode == 0, proc.stderr
    assert not (tmp_path / "state.json").exists(), "разовая проба не должна писать файл сторожа"


def test_manual_probe_failure_is_reported(tmp_path):
    # Импорт rclpy упал — причина в stderr, не трейс и не молчаливый ноль.
    fake = _fake_dir(tmp_path)
    env = _env(fake, tmp_path / "state.json")
    proc = subprocess.run([sys.executable, str(PROBE)], capture_output=True, text=True, env=env, timeout=30)
    assert proc.returncode == 1, proc.stderr
    assert "probe failed" in proc.stderr


# --- стартовый скрипт: сторож запускается и не держит контейнер -------------


def test_start_script_launches_supervised_watcher_before_wait():
    text = START.read_text(encoding="utf-8")
    launch = "python3 /scripts/lifecycle_probe.py --supervise &"
    assert text.count(launch) == 1
    tail = text[text.index(launch) :]
    # Обвязка вечная: без disown `wait` не вернулся бы, когда все узлы Nav2 умерли.
    # Голый disown под set -e роняет скрипт, если задача уже завершилась.
    assert 'disown "$!" 2>/dev/null || true' in tail
    assert tail.rstrip().endswith("wait")
    assert tail.index("disown") < tail.rindex("wait")


def test_start_script_survives_watcher_that_exits_at_once(tmp_path):
    # Сторож не запустился (нет файла, упал на импорте): Nav2 всё равно стартует и ждёт свои узлы.
    script = tmp_path / "tail.sh"
    text = START.read_text(encoding="utf-8")
    tail = text[text.index("python3 /scripts/lifecycle_probe.py --supervise &") :]
    script.write_text(
        "set -e\npython3() { return 7; }\nsleep 0.3 &\n" + tail + "\necho reached-end\n", encoding="utf-8"
    )
    proc = subprocess.run(["bash", str(script)], capture_output=True, text=True, timeout=20)
    assert proc.returncode == 0, proc.stderr
    assert "reached-end" in proc.stdout


def test_supervise_restarts_watcher_after_every_exit():
    runs: list[list[str]] = []
    pauses: list[float] = []
    codes = iter([1, -11, 0])

    def run(command):
        runs.append(list(command))
        return next(codes)

    code = supervise(["python3", "probe.py", "--watch"], run=run, sleep=pauses.append, rounds=3, log=lambda _line: None)
    assert runs == [["python3", "probe.py", "--watch"]] * 3
    assert pauses == [WATCH_RESPAWN_PAUSE_S] * 3
    assert code == 0


def test_supervise_mode_runs_the_watcher(monkeypatch):
    seen: dict[str, list[str]] = {}

    def fake_supervise(command):
        seen["command"] = list(command)
        return 0

    monkeypatch.setattr(lifecycle_probe, "supervise", fake_supervise)
    assert lifecycle_probe.main(["--supervise"]) == 0
    assert seen["command"][0] == sys.executable
    assert Path(seen["command"][1]) == PROBE
    assert seen["command"][2:] == ["--watch"]


# --- сторож: цикл, запись, новая сессия при молчании -----------------------


class _Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def now(self) -> float:
        return self.t


class _FakeSession:
    """Сессия сторожа без ROS. Ответ узла ``None`` — сервис не виден.

    ``answers`` — словарь или функция от времени подменных часов: так один прогон ``watch``
    видит, как nav2 замолкает и возвращается.
    """

    opened: list["_FakeSession"] = []

    def __init__(self, clock: _Clock, answers) -> None:
        self.clock = clock
        self._answers = answers
        self.closed = 0
        _FakeSession.opened.append(self)

    def _answer(self, name: str) -> str | None:
        answers = self._answers(self.clock.t) if callable(self._answers) else self._answers
        return answers.get(name)

    def spin_once(self, timeout_s: float) -> None:
        self.clock.t += max(timeout_s, 0.001)

    def service_ready(self, name: str) -> bool:
        return self._answer(name) is not None

    def call_state(self, name: str, _timeout_s: float) -> str | None:
        return self._answer(name)

    def close(self) -> None:
        self.closed += 1


@pytest.fixture
def sessions():
    _FakeSession.opened = []
    return _FakeSession.opened


def _watch(tmp_path: Path, clock: _Clock, answers, cycles: int, log: list[str] | None = None) -> Path:
    state = tmp_path / "state.json"
    lines = log if log is not None else []
    code = watch(
        str(state),
        now=clock.now,
        open_session=lambda _nodes: _FakeSession(clock, answers),
        cycles=cycles,
        log=lines.append,
    )
    assert code == 0
    return state


def test_watch_writes_fresh_verdict_every_period(tmp_path, sessions):
    clock = _Clock()
    answers: dict[str, str | None] = {node: "active" for node in NODES}
    state = _watch(tmp_path, clock, answers, cycles=1)
    first = read_state(str(state))
    assert first is not None and first["code"] == 0 and first["reason"] == ""
    assert check_state(first, clock.now()) == (0, "")

    answers["planner_server"] = "inactive"
    started = clock.now()
    state = _watch(tmp_path, clock, answers, cycles=3)
    record = read_state(str(state))
    assert record is not None and record["code"] == 1
    assert "/planner_server is 'inactive'" in record["reason"]
    # Три опроса — два полных периода между ними: запись всегда моложе порога устаревания.
    assert clock.now() - started >= 2 * WATCH_PERIOD_S
    assert clock.now() - record["monotonic"] < STATE_STALE_AFTER_S
    # Одна сессия на весь цикл, закрыта ровно один раз.
    assert [session.closed for session in sessions] == [1, 1]


def test_watch_keeps_one_session_while_any_node_answers(tmp_path, sessions):
    # Два узла легли, один отвечает: молчит nav2, а не сессия сторожа — новую не открываем.
    clock = _Clock()
    answers: dict[str, str | None] = {"controller_server": None, "planner_server": None, "bt_navigator": "active"}
    _watch(tmp_path, clock, answers, cycles=60)
    assert clock.now() - 100.0 > 4 * WATCH_SILENT_RESET_S
    assert len(sessions) == 1


def test_watch_opens_new_session_after_silence_with_backoff(tmp_path, sessions):
    # Молчат все три: может молчать сама сессия (роутер перезапускался). Новая — через 60 с, потом
    # через 120, 240…: лежащий сутки nav2 не возвращает 215 узлов в час.
    clock = _Clock()
    log: list[str] = []
    answers: dict[str, str | None] = {node: None for node in NODES}
    state = _watch(tmp_path, clock, answers, cycles=84, log=log)  # 84 опроса по 5 с = 7 минут тишины
    elapsed = clock.now() - 100.0
    assert 400.0 <= elapsed <= 440.0, elapsed
    # Первая новая сессия — после 60 с тишины, вторая — ещё через 120 с; третья была бы ещё через
    # 240 с, уже за пределами прогона.
    assert len(sessions) == 3, len(sessions)
    assert len(log) == 2 and all("opening a new zenoh session" in line for line in log)
    assert [session.closed for session in sessions] == [1, 1, 1]
    # Итог честный всё это время: три «no answer», запись свежая.
    record = read_state(str(state))
    assert record is not None and record["code"] == 1
    assert record["reason"].count("no answer") == 3
    assert next_reset_pause(WATCH_SILENT_RESET_S) == 2 * WATCH_SILENT_RESET_S
    assert next_reset_pause(WATCH_SILENT_RESET_MAX_S) == WATCH_SILENT_RESET_MAX_S


def test_watch_resets_backoff_once_a_node_answers(tmp_path, sessions):
    # Тишина 70 с → новая сессия, пауза стала 120 с. Узлы ответили → пауза снова 60 с: вторая тишина
    # даёт новую сессию через минуту, а не через две.
    clock = _Clock()
    silence = {node: None for node in NODES}
    alive = {node: "active" for node in NODES}

    def answers(t: float) -> dict[str, str | None]:
        return alive if 170.0 <= t < 185.0 else silence

    _watch(tmp_path, clock, answers, cycles=36)  # 36 опросов по 5 с = 3 минуты
    elapsed = clock.now() - 100.0
    assert 170.0 <= elapsed <= 185.0, elapsed
    # Начальная сессия, новая на первой тишине и новая на второй. Без сброса паузы вторая тишина
    # (с 85-й секунды) дождалась бы новой сессии только к 205-й — за пределами прогона.
    assert len(sessions) == 3, len(sessions)


def test_silent_means_nobody_answered():
    assert silent({"a": None, "b": ""})
    assert not silent({"a": None, "b": "inactive"})
    assert not silent({"a": "active", "b": None})


def test_session_forgets_request_that_never_completed(monkeypatch):
    # Зависший сервер: без remove_pending_request клиент копил бы по запросу на каждый опрос.
    import types

    removed: list[object] = []

    class Future:
        def done(self) -> bool:
            return False

    class Client:
        def service_is_ready(self) -> bool:
            return True

        def call_async(self, _request):
            return Future()

        def remove_pending_request(self, future) -> None:
            removed.append(future)

    class Node:
        def create_client(self, _srv, _name):
            return Client()

        def destroy_node(self) -> None:
            return None

    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda: None
    rclpy.shutdown = lambda: None
    rclpy.create_node = lambda _name: Node()
    rclpy.spin_once = lambda _node, timeout_sec=0.0: None
    rclpy.spin_until_future_complete = lambda _node, _future, timeout_sec=0.0: None
    srv = types.ModuleType("lifecycle_msgs.srv")
    srv.GetState = type("GetState", (), {"Request": type("Request", (), {})})
    package = types.ModuleType("lifecycle_msgs")
    package.srv = srv
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "lifecycle_msgs", package)
    monkeypatch.setitem(sys.modules, "lifecycle_msgs.srv", srv)

    session = lifecycle_probe._Session(NODES)
    try:
        assert session.call_state("bt_navigator", 0.1) is None
    finally:
        session.close()
    assert len(removed) == 1


def test_session_closes_context_when_node_creation_fails(monkeypatch):
    # create_node упал после init: без shutdown следующая попытка сторожа падала бы на повторном init.
    import types

    calls: list[str] = []
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda: calls.append("init")
    rclpy.shutdown = lambda: calls.append("shutdown")

    def create_node(_name):
        raise RuntimeError("no router")

    rclpy.create_node = create_node
    srv = types.ModuleType("lifecycle_msgs.srv")
    srv.GetState = type("GetState", (), {"Request": type("Request", (), {})})
    package = types.ModuleType("lifecycle_msgs")
    package.srv = srv
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "lifecycle_msgs", package)
    monkeypatch.setitem(sys.modules, "lifecycle_msgs.srv", srv)

    with pytest.raises(RuntimeError, match="no router"):
        lifecycle_probe._Session(NODES)
    assert calls == ["init", "shutdown"]


# --- файл состояния: что healthcheck считает правдой ------------------------


def test_state_roundtrip_is_atomic(tmp_path):
    state = tmp_path / "state.json"
    write_state(str(state), 1, "nav2 healthcheck: /bt_navigator no answer within 3s", 42.5)
    assert read_state(str(state)) == {
        "monotonic": 42.5,
        "code": 1,
        "reason": "nav2 healthcheck: /bt_navigator no answer within 3s",
    }
    assert sorted(path.name for path in tmp_path.iterdir()) == ["state.json"]


@pytest.mark.parametrize(
    "content",
    [
        "",
        "not json",
        "[]",
        "{}",
        '{"monotonic": "1", "code": 0}',
        '{"monotonic": 1.0, "code": true}',
        '{"monotonic": 1.0}',
    ],
)
def test_unreadable_state_is_no_state(tmp_path, content):
    state = tmp_path / "state.json"
    state.write_text(content, encoding="utf-8")
    assert read_state(str(state)) is None
    code, reason = check_state(read_state(str(state)), 10.0)
    assert code == 1 and "no lifecycle watch state" in reason


def test_check_state_trusts_only_fresh_records():
    fresh = {"monotonic": 100.0, "code": 0, "reason": ""}
    assert check_state(fresh, 100.0 + STATE_STALE_AFTER_S) == (0, "")
    code, reason = check_state(fresh, 100.0 + STATE_STALE_AFTER_S + 0.5)
    assert code == 1 and "old" in reason and "stuck or dead" in reason
    # Запись «из будущего» — не от этого сторожа: тоже красный.
    code, reason = check_state(fresh, 90.0)
    assert code == 1 and "stuck or dead" in reason


def test_check_state_passes_failure_reason_through():
    failing = {"monotonic": 100.0, "code": 1, "reason": "nav2 healthcheck: /planner_server is 'inactive', want active"}
    assert check_state(failing, 101.0) == (1, "nav2 healthcheck: /planner_server is 'inactive', want active")
    code, reason = check_state({"monotonic": 100.0, "code": 3, "reason": ""}, 101.0)
    assert code == 1 and "without a reason" in reason


# --- чистые функции: дедлайн и вердикт, без подмены ROS ---------------------


def test_verdict_names_every_failure():
    code, reason = verdict(
        {
            "controller_server": "active",
            "planner_server": "inactive",
            "bt_navigator": None,
        }
    )
    assert code == 1
    assert "/planner_server" in reason and "inactive" in reason
    assert "/bt_navigator" in reason and "no answer" in reason
    assert "/controller_server" not in reason


def test_collect_states_stops_at_deadline():
    # Зависший первый вызов не выходит за общий дедлайн и не съедает остальных:
    # каждый получает долю остатка, сумма не больше дедлайна.
    clock = {"t": 0.0}

    def now() -> float:
        return clock["t"]

    def spin_once(_timeout: float) -> None:
        clock["t"] += 0.01

    asked: list[tuple[str, float]] = []

    def call_state(name: str, timeout_s: float) -> str | None:
        asked.append((name, timeout_s))
        clock["t"] += timeout_s
        if name == "controller_server":
            return None
        return "active"

    states = collect_states(NODES, PROBE_DEADLINE_S, now, spin_once, lambda _name: True, call_state)
    assert states["controller_server"] is None
    assert states["planner_server"] == "active"
    assert states["bt_navigator"] == "active"
    assert clock["t"] <= PROBE_DEADLINE_S + 0.02
    assert sum(timeout for _name, timeout in asked) <= PROBE_DEADLINE_S


def test_collect_states_reports_node_that_never_appears():
    clock = {"t": 0.0}

    def now() -> float:
        return clock["t"]

    def spin_once(timeout_s: float) -> None:
        clock["t"] += timeout_s

    states = collect_states(
        NODES,
        0.2,
        now,
        spin_once,
        lambda name: name != "planner_server",
        lambda name, _timeout: "active",
    )
    assert states["planner_server"] is None
    assert states["controller_server"] == "active"
    assert clock["t"] <= 0.2 + 0.01
