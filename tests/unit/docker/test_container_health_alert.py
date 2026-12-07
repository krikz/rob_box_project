"""#5261: сторож контейнеров — сообщение владельцу, когда контейнер красный дольше пяти минут, без спама.

Логика порогов и склейки — чистый модуль ``alert_rules``; сеть, часы и диск здесь подменены.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
HEALTH_DIR = REPO / "docker" / "common" / "scripts" / "health"

sys.path.insert(0, str(HEALTH_DIR))
import alert_rules as rules  # noqa: E402
import container_agent as agent  # noqa: E402
import container_alert as alert  # noqa: E402

T0 = 1_800_000_000.0
TICK = 30.0


def box(
    name,
    state="running",
    health="healthy",
    reason="",
    exit_code=0,
    started_at="2026-12-07T15:35:39Z",
    restart_count=0,
    restart_policy="unless-stopped",
):
    return {
        "name": name,
        "state": state,
        "health": health,
        "reason": reason,
        "exit_code": exit_code,
        "started_at": started_at,
        "restart_count": restart_count,
        "restart_policy": restart_policy,
    }


def snap(host, *containers, hil=False):
    return {"host": host, "project": host, "time": 0.0, "hil_locked": hil, "containers": list(containers)}


class Robot:
    """Подменный робот: снимки трёх узлов меняются по ходу теста, сообщения копятся в ``sent``."""

    def __init__(self):
        self.state = rules.new_state()
        self.now = T0
        self.sent: list[str] = []
        self.snapshots = {
            "main": snap("main", box("nav2"), box("rtabmap")),
            "vision": snap("vision", box("oak-d")),
            "sound": snap("sound", box("telegram-bot")),
        }
        self.telegram_up = True
        self.agents = {host: f"http://{host}" for host in self.snapshots}

    def _fetch(self, url):
        return self.snapshots[url.removeprefix("http://")]

    def _send(self, text):
        if self.telegram_up:
            self.sent.append(text)
        return self.telegram_up

    def run(self, seconds):
        """Прожить ``seconds`` тактами по 30 с."""
        for _ in range(int(seconds / TICK)):
            self.now += TICK
            alert.tick(self.state, self.agents, self.now, self._fetch, self._send)

    def set(self, host, *containers, hil=False):
        self.snapshots[host] = snap(host, *containers, hil=hil)


UNHEALTHY_NAV2 = box("nav2", health="unhealthy", reason="nav2 healthcheck: /planner_server is 'inactive', want active")


# --- порог и одно сообщение на случай -----------------------------------------------------------------------


def test_healthy_robot_is_silent_for_a_day():
    robot = Robot()
    robot.run(24 * 3600)
    assert robot.sent == []


def test_red_shorter_than_five_minutes_is_silent():
    robot = Robot()
    robot.run(60)
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(4 * 60)
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(3600)
    assert robot.sent == []


def test_red_for_five_minutes_gives_one_message_with_reason():
    # Случай 6–7 декабря: nav2 unhealthy сутки. Одно сообщение через пять минут, и больше ни одного за сутки.
    robot = Robot()
    robot.run(60)
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(4 * 60 + 30)
    assert robot.sent == []
    robot.run(60)
    assert len(robot.sent) == 1
    assert robot.sent[0].startswith("🔴 Сторож: на роботе красное")
    assert (
        "Main / nav2 — красный 5 мин: unhealthy: nav2 healthcheck: /planner_server is 'inactive', want active"
        in robot.sent[0]
    )
    robot.run(24 * 3600)
    assert len(robot.sent) == 1, robot.sent


def test_recovery_gives_one_message_with_duration():
    robot = Robot()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(14 * 60)
    assert len(robot.sent) == 1
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(90)
    assert len(robot.sent) == 1, "зелёный меньше двух минут — ещё не возврат"
    robot.run(60)
    assert len(robot.sent) == 2
    assert robot.sent[1].startswith("🟢 Сторож: вернулось")
    assert "Main / nav2 — был красным 14 мин" in robot.sent[1]
    robot.run(24 * 3600)
    assert len(robot.sent) == 2


def test_short_green_gap_does_not_split_the_incident():
    # Красный 4 мин, зелёный 30 с, снова красный: это один случай, сообщение — через пять минут от первого красного.
    robot = Robot()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(4 * 60)
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(30)
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(60)
    assert len(robot.sent) == 1
    # И обратно: после сообщения короткий зелёный не даёт «вернулось» и второго красного.
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(60)
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(3600)
    assert len(robot.sent) == 1, robot.sent


def test_starting_is_neither_red_nor_green():
    robot = Robot()
    robot.set("main", box("nav2", health="starting"), box("rtabmap"))
    robot.run(3600)
    assert robot.sent == []
    # Красный контейнер перезапустили: starting не обрывает красную полосу и не считается возвратом.
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    robot.set("main", box("nav2", health="starting", started_at="2026-12-07T18:00:00Z"), box("rtabmap"))
    robot.run(10 * 60)
    assert len(robot.sent) == 1
    robot.set("main", box("nav2", started_at="2026-12-07T18:00:00Z"), box("rtabmap"))
    robot.run(150)
    assert len(robot.sent) == 2 and robot.sent[1].startswith("🟢")


# --- что считается красным -----------------------------------------------------------------------------------


def test_stopped_container_that_used_to_run_is_red():
    robot = Robot()
    robot.run(60)
    robot.set("main", box("nav2"), box("rtabmap", state="exited", health="none", exit_code=137))
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    assert "Main / rtabmap — красный 5 мин: не работает: exited, код выхода 137" in robot.sent[0]


def test_vanished_container_is_red_once_and_then_forgotten():
    robot = Robot()
    robot.run(60)
    robot.set("main", box("nav2"))  # rtabmap пропал из docker
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    assert "Main / rtabmap — красный 5 мин: контейнер пропал" in robot.sent[0]
    robot.run(3 * 24 * 3600)
    assert len(robot.sent) == 1
    assert "main/rtabmap" not in robot.state["containers"], "через сутки пропавший контейнер забыт"


def test_finished_one_shot_container_is_not_red():
    robot = Robot()
    robot.set("main", box("nav2"), box("migrate", health="none", restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"), box("migrate", state="exited", health="none", exit_code=0, restart_policy="no"))
    robot.run(3600)
    assert robot.sent == []
    # А упавший одноразовый — красный.
    robot.set("main", box("nav2"), box("migrate", state="exited", health="none", exit_code=2, restart_policy="no"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1 and "код выхода 2" in robot.sent[0]


def test_finished_one_shot_container_removed_later_is_forgotten_silently():
    # Приёмка 07.12: пустышку, отработавшую с кодом 0, убрали — сторож не должен писать «контейнер пропал».
    robot = Robot()
    robot.set("main", box("nav2"), box("migrate", health="none", restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"), box("migrate", state="exited", health="none", exit_code=0, restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"))  # docker rm
    robot.run(3600)
    assert robot.sent == []
    assert "main/migrate" not in robot.state["containers"]


def test_failed_one_shot_container_removed_later_is_still_reported():
    robot = Robot()
    robot.set("main", box("nav2"), box("migrate", health="none", restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"), box("migrate", state="exited", health="none", exit_code=2, restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1 and "Main / migrate" in robot.sent[0]


def test_one_shot_container_started_again_and_then_lost_is_reported():
    # «Отработал» — свойство последнего снимка, а не клеймо: запустили снова и он пропал на ходу — это пропажа.
    robot = Robot()
    robot.set("main", box("nav2"), box("migrate", health="none", restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"), box("migrate", state="exited", health="none", exit_code=0, restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"), box("migrate", health="none", restart_policy="no"))
    robot.run(60)
    robot.set("main", box("nav2"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1 and "Main / migrate — красный 5 мин: контейнер пропал" in robot.sent[0]


def test_state_saved_before_the_finished_flag_still_loads():
    # Состояние сторожа лежит на диске: запись, сохранённая прежней версией, поля finished не имеет.
    robot = Robot()
    robot.run(60)
    for record in robot.state["containers"].values():
        record.pop("finished", None)
    robot.set("main", box("nav2"))  # rtabmap пропал
    robot.run(6 * 60)
    assert len(robot.sent) == 1 and "Main / rtabmap — красный 5 мин: контейнер пропал" in robot.sent[0]


def test_container_that_never_ran_is_ignored():
    robot = Robot()
    robot.set("main", box("nav2"), box("ollama", state="created", health="none"))
    robot.run(3600)
    assert robot.sent == []


def test_container_without_healthcheck_is_green_while_running():
    assert rules.classify(box("promtail", health="none"), was_running=True) == (rules.GREEN, "")
    assert rules.classify(box("nav2", health="unhealthy"), was_running=True) == (rules.RED, "unhealthy")


# --- склейка и паузы между сообщениями ------------------------------------------------------------------------


def test_containers_gone_red_together_share_one_message():
    robot = Robot()
    robot.run(60)
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap", health="unhealthy", reason="icp_odometry is not running"))
    robot.set("vision", box("oak-d", state="exited", health="none", exit_code=1))
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    for line in ("Main / nav2", "Main / rtabmap", "Vision / oak-d"):
        assert line in robot.sent[0]


def test_red_messages_are_at_least_five_minutes_apart():
    # nav2 покраснел, через минуту rtabmap: первое сообщение про nav2, второе — не раньше чем через пять минут.
    robot = Robot()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(60)
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap", health="unhealthy", reason="icp_odometry is not running"))
    robot.run(4 * 60 + 30)
    assert len(robot.sent) == 1 and "rtabmap" not in robot.sent[0]
    first_at = robot.now
    robot.run(4 * 60)
    assert len(robot.sent) == 1, "rtabmap красный уже пять минут, но пауза между красными сообщениями не вышла"
    robot.run(90)
    assert len(robot.sent) == 2 and "Main / rtabmap" in robot.sent[1]
    assert robot.now - first_at >= rules.RED_MESSAGE_EVERY_S


def test_many_lines_are_capped():
    robot = Robot()
    robot.set("main", *[box(f"svc{i}", health="unhealthy", reason="x") for i in range(20)])
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    lines = robot.sent[0].splitlines()
    assert len(lines) == 1 + rules.MAX_LINES + 1
    assert lines[-1] == f"и ещё {20 - rules.MAX_LINES}"


# --- мигание --------------------------------------------------------------------------------------------------


def _incident(robot, red_minutes=6, green_minutes=3):
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(red_minutes * 60)
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(green_minutes * 60)


def test_flapping_container_goes_quiet_after_third_incident():
    robot = Robot()
    _incident(robot)
    _incident(robot)
    assert [message[0] for message in robot.sent] == ["🔴", "🟢", "🔴", "🟢"]
    _incident(robot)
    assert len(robot.sent) == 5
    assert "мигает, красный 3-й раз за час" in robot.sent[4]
    assert "Молчу про него, пока не простоит зелёным 30 мин" in robot.sent[4]
    # Дальше мигает ещё два часа — тишина.
    for _ in range(12):
        _incident(robot)
    assert len(robot.sent) == 5, robot.sent[5:]
    # Простоял зелёным полчаса — одно сообщение, и слежение как обычно.
    robot.run(31 * 60)
    assert len(robot.sent) == 6
    assert "Main / nav2 — зелёный 30 мин подряд, снова слежу как обычно" in robot.sent[5]
    _incident(robot)
    assert len(robot.sent) == 8 and robot.sent[6].startswith("🔴") and "мигает" not in robot.sent[6]


def test_incidents_an_hour_apart_are_not_flapping():
    robot = Robot()
    for _ in range(4):
        _incident(robot, red_minutes=6, green_minutes=40)
    assert [message[0] for message in robot.sent] == ["🔴", "🟢"] * 4
    assert not any("мигает" in message for message in robot.sent)


# --- перезапуск по кругу --------------------------------------------------------------------------------------


def test_restart_loop_is_reported_once():
    robot = Robot()
    robot.run(60)
    for attempt in range(1, 6):
        robot.set(
            "vision", box("oak-d", health="starting", started_at=f"2026-12-07T16:0{attempt}:00Z", restart_count=attempt)
        )
        robot.run(60)
    loops = [message for message in robot.sent if "перезапускается по кругу" in message]
    assert len(loops) == 1, robot.sent
    assert "Vision / oak-d — перезапускается по кругу: стартов 3 за 10 мин" in loops[0]
    robot.set("vision", box("oak-d", started_at="2026-12-07T16:05:00Z", restart_count=5))
    robot.run(11 * 60)
    assert robot.sent[-1].startswith("🟢") and "Vision / oak-d — перестал перезапускаться" in robot.sent[-1]
    count = len(robot.sent)
    robot.run(3600)
    assert len(robot.sent) == count


def test_single_restart_is_not_a_loop():
    # Деплой перезапускает каждый контейнер один раз; роутер zenoh, убитый по памяти, — тоже один старт.
    robot = Robot()
    robot.run(60)
    robot.set("vision", box("oak-d", started_at="2026-12-07T17:00:00Z", restart_count=1))
    robot.run(3600)
    assert robot.sent == []


# --- узел молчит, HIL -----------------------------------------------------------------------------------------


def test_silent_pi_is_reported_once_and_containers_are_not_judged():
    robot = Robot()
    robot.run(60)
    robot.snapshots["vision"] = None
    robot.run(4 * 60 + 30)
    assert robot.sent == []
    robot.run(60)
    assert len(robot.sent) == 1
    assert "Vision Pi не отвечает 5 мин: агент здоровья недоступен" in robot.sent[0]
    assert "oak-d" not in robot.sent[0]
    robot.run(6 * 3600)
    assert len(robot.sent) == 1
    robot.set("vision", box("oak-d"))
    robot.run(60)
    assert len(robot.sent) == 2 and "Vision Pi снова отвечает" in robot.sent[1]


def test_short_agent_outage_is_silent():
    robot = Robot()
    robot.snapshots["main"] = None
    robot.run(4 * 60)
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(3600)
    assert robot.sent == []


def test_hil_lock_on_main_silences_the_whole_robot():
    # HIL гасит ros2-control и lslidar на Main и oak-d на Vision намеренно; замок стоит только на Main.
    robot = Robot()
    robot.run(60)
    robot.set("main", box("nav2"), box("rtabmap", state="exited", exit_code=0), hil=True)
    robot.set("vision", box("oak-d", state="exited", exit_code=0))
    robot.run(3 * 3600)
    assert robot.sent == []
    # HIL снят, контейнеры вернулись — тишина; не вернулся — обычные пять минут с этого момента.
    robot.set("main", box("nav2"), box("rtabmap"))
    robot.run(4 * 60)
    assert robot.sent == []
    robot.run(2 * 60)
    assert len(robot.sent) == 1 and "Vision / oak-d" in robot.sent[0]


# --- отправка не удалась, перезапуск сторожа ------------------------------------------------------------------


def test_unsent_message_is_retried_not_lost_and_not_doubled():
    robot = Robot()
    robot.telegram_up = False
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(20 * 60)
    assert robot.sent == []
    robot.telegram_up = True
    robot.run(30)
    assert len(robot.sent) == 1 and "Main / nav2 — красный 20 мин" in robot.sent[0]
    robot.run(3600)
    assert len(robot.sent) == 1


def test_restart_in_the_middle_of_incident_does_not_repeat_the_message(tmp_path):
    state_path = tmp_path / "state" / "alert_state.json"
    robot = Robot()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    alert.save_state(str(state_path), robot.state)
    assert sorted(path.name for path in state_path.parent.iterdir()) == ["alert_state.json"]

    reborn = Robot()
    reborn.state = alert.load_state(str(state_path))
    reborn.now = robot.now
    reborn.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    reborn.run(3600)
    assert reborn.sent == [], "о красном nav2 уже сказано до перезапуска"
    reborn.set("main", box("nav2"), box("rtabmap"))
    reborn.run(150)
    assert len(reborn.sent) == 1 and "Main / nav2 — был красным" in reborn.sent[0]


@pytest.mark.parametrize("content", ["", "not json", "[]", '{"version": 2}'])
def test_broken_state_file_starts_clean(tmp_path, content):
    path = tmp_path / "alert_state.json"
    path.write_text(content, encoding="utf-8")
    assert alert.load_state(str(path)) == rules.new_state()
    assert alert.load_state(str(tmp_path / "missing.json")) == rules.new_state()


def test_run_loop_survives_a_broken_snapshot_and_saves_state(tmp_path, capsys):
    state_path = tmp_path / "alert_state.json"
    calls = {"n": 0}

    def fetch(_url):
        calls["n"] += 1
        if calls["n"] == 1:
            return {"containers": [{"name": None}, "мусор"]}  # кривой снимок: такт падает, цикл живёт
        return snap("main", UNHEALTHY_NAV2)

    clock = {"t": T0}

    def now():
        clock["t"] += 200.0
        return clock["t"]

    sent: list[str] = []
    code = alert.run(
        {"main": "http://main"},
        str(state_path),
        lambda text: sent.append(text) or True,
        fetch=fetch,
        clock=now,
        sleep=lambda _s: None,
        ticks=4,
    )
    assert code == 0
    assert len(sent) == 1 and "Main / nav2" in sent[0]
    assert json.loads(state_path.read_text(encoding="utf-8"))["containers"]["main/nav2"]["alerted"] is True
    assert "такт упал" in capsys.readouterr().out


# --- сторож: окружение и healthcheck --------------------------------------------------------------------------


def test_agents_are_parsed_from_environment_string():
    assert alert.parse_agents(alert.DEFAULT_AGENTS) == {
        "main": "http://10.1.1.10:9108",
        "vision": "http://10.1.1.21:9108",
        "sound": "http://10.1.1.22:9108",
    }
    assert alert.parse_agents(" main = http://a:1/ , , кривое, x=ftp://b ") == {"main": "http://a:1"}


def test_check_is_red_without_token_or_stale_loop(tmp_path, monkeypatch):
    heartbeat = tmp_path / "heartbeat"
    monkeypatch.delenv("HEALTH_ALERT_DRY_RUN", raising=False)
    monkeypatch.delenv("TELEGRAM_BOT_TOKEN", raising=False)
    monkeypatch.setenv("HEALTH_ALERT_CHAT_ID", "1")
    code, reason = alert.check(str(heartbeat), now=100.0)
    assert code == 1 and "TELEGRAM_BOT_TOKEN" in reason

    monkeypatch.setenv("TELEGRAM_BOT_TOKEN", "x")
    code, reason = alert.check(str(heartbeat), now=100.0)
    assert code == 1 and "нет отметки цикла" in reason

    heartbeat.write_text("100.0", encoding="utf-8")
    assert alert.check(str(heartbeat), now=100.0 + alert.HEARTBEAT_STALE_S) == (0, "")
    code, reason = alert.check(str(heartbeat), now=101.0 + alert.HEARTBEAT_STALE_S)
    assert code == 1 and "цикл молчит" in reason


def test_token_never_reaches_the_log(monkeypatch, capsys):
    secret = "123456:SECRET-TOKEN"

    def boom(request, timeout=0.0):
        raise OSError(f"cannot reach {request.full_url}")

    monkeypatch.setattr(alert.urllib.request, "urlopen", boom)
    assert alert.send_telegram(secret, "42", "текст") is False
    out = capsys.readouterr()
    assert secret not in out.out and secret not in out.err
    assert "Telegram недоступен: OSError" in out.out


def test_dry_run_prints_instead_of_sending(monkeypatch, capsys):
    monkeypatch.setenv("HEALTH_ALERT_DRY_RUN", "1")
    send = alert.make_sender()
    assert send("🔴 Сторож: проверка") is True
    assert "🔴 Сторож: проверка" in capsys.readouterr().out


# --- агент: снимок из docker ----------------------------------------------------------------------------------


def _inspect(name, status="running", health="healthy", output="", exit_code=0, probe_exit=1, policy="unless-stopped"):
    state = {"Status": status, "ExitCode": exit_code, "StartedAt": "2026-12-07T15:35:39.2Z"}
    if health != "none":
        state["Health"] = {"Status": health, "Log": [{"ExitCode": probe_exit, "Output": output}]}
    return {"Name": f"/{name}", "State": state, "RestartCount": 2, "HostConfig": {"RestartPolicy": {"Name": policy}}}


def test_agent_reports_only_its_compose_project():
    listing = [
        {"Id": "a", "Labels": {"com.docker.compose.project": "main"}},
        {"Id": "b", "Labels": {"com.docker.compose.project": "hil"}},
        {"Id": "c", "Labels": {}},
    ]
    inspects = {
        "a": _inspect("nav2", health="unhealthy", output="nav2 healthcheck: /bt_navigator no answer within 3s\n")
    }

    def get(path):
        return listing if path.startswith("/containers/json") else inspects[path.split("/")[2]]

    result = agent.snapshot("main", "main", get=get, now=lambda: 5.0)
    assert result["host"] == "main" and result["hil_locked"] is False and result["time"] == 5.0
    assert result["containers"] == [
        {
            "name": "nav2",
            "state": "running",
            "health": "unhealthy",
            "exit_code": 0,
            "started_at": "2026-12-07T15:35:39.2Z",
            "restart_count": 2,
            "restart_policy": "unless-stopped",
            "reason": "nav2 healthcheck: /bt_navigator no answer within 3s",
        }
    ]


def test_agent_reason_drops_ansi_and_zenoh_noise():
    output = (
        "\x1b[2m2026-12-07T13:00:34.775662Z\x1b[0m \x1b[33m WARN\x1b[0m ThreadId(01) \x1b[2mzenoh_config\x1b[0m: "
        "`routing.router.peers_failover_brokering` is deprecated\n"
        "nav2 healthcheck: /planner_server is 'inactive', want active\n"
        "nav2 healthcheck: /bt_navigator is 'inactive', want active\n"
    )
    assert agent.clean_reason(output) == (
        "nav2 healthcheck: /planner_server is 'inactive', want active; "
        "nav2 healthcheck: /bt_navigator is 'inactive', want active"
    )
    assert len(agent.clean_reason("x" * 1000)) == agent.REASON_MAX


def test_agent_names_probe_timeout_and_keeps_healthy_quiet():
    timed_out = agent.describe(_inspect("nav2", health="unhealthy", output="", probe_exit=-1))
    assert timed_out["reason"] == "проверка не уложилась в timeout"
    assert agent.describe(_inspect("nav2", output="шум"))["reason"] == ""
    no_healthcheck = agent.describe(_inspect("promtail", health="none"))
    assert no_healthcheck["health"] == "none" and no_healthcheck["restart_count"] == 2


def test_agent_sees_hil_lock(tmp_path):
    lock = tmp_path / "hil.lock"
    get = lambda path: []  # noqa: E731
    assert agent.snapshot("main", "main", str(lock), get=get)["hil_locked"] is False
    lock.write_text("", encoding="utf-8")
    assert agent.snapshot("main", "main", str(lock), get=get)["hil_locked"] is True
    assert agent.snapshot("vision", "vision", "", get=get)["hil_locked"] is False


# --- compose: агент на каждой Pi, сторож на Sound -------------------------------------------------------------


def _services(pi):
    return yaml.safe_load((REPO / "docker" / pi / "docker-compose.yaml").read_text(encoding="utf-8"))["services"]


@pytest.mark.parametrize("pi", ["main", "vision", "sound"])
def test_every_pi_runs_an_agent_for_its_own_project(pi):
    service = _services(pi)["health-agent"]
    environment = dict(item.split("=", 1) for item in service["environment"])
    assert environment["HEALTH_AGENT_HOST"] == pi
    # Имя compose-проекта = имя каталога docker/<pi>: по нему агент отбирает контейнеры.
    assert environment["HEALTH_AGENT_PROJECT"] == pi
    assert "/var/run/docker.sock:/var/run/docker.sock:ro" in service["volumes"]
    assert "../common/scripts:/ros_scripts:ro" in service["volumes"]
    assert service["entrypoint"] == ["python3", "/ros_scripts/health/container_agent.py"]
    assert service["network_mode"] == "host"
    assert service["restart"] == "unless-stopped"
    assert "profiles" not in service, "сигнал о красном — не часть необязательного мониторинга"
    assert "depends_on" not in service, "агент обязан отвечать и при красном роутере"
    assert f":{agent.DEFAULT_PORT}/health" in service["healthcheck"]["test"][1]


def test_hil_lock_is_visible_to_main_agent():
    service = _services("main")["health-agent"]
    environment = dict(item.split("=", 1) for item in service["environment"])
    assert environment["HEALTH_AGENT_HIL_LOCK"] == "/host_tmp/hil.lock"
    assert any(volume.startswith("/tmp:/host_tmp:ro") for volume in service["volumes"])
    # Тот же путь замка, что в scripts/hil: /tmp/hil.lock на Main Pi.
    assert "/tmp/hil.lock" in (REPO / "scripts" / "hil" / "hil.sh").read_text(encoding="utf-8")


def test_alert_runs_on_sound_with_token_and_persistent_state():
    compose = yaml.safe_load((REPO / "docker" / "sound" / "docker-compose.yaml").read_text(encoding="utf-8"))
    service = compose["services"]["health-alert"]
    assert service["entrypoint"] == ["python3", "/ros_scripts/health/container_alert.py"]
    assert ".env.secrets" in service["env_file"]
    assert "health-alert-state:/state" in service["volumes"]
    assert "health-alert-state" in compose["volumes"]
    environment = dict(item.split("=", 1) for item in service["environment"])
    assert environment["HEALTH_ALERT_STATE"] == alert.STATE_PATH
    # Адреса агентов по умолчанию в compose и в коде — одни и те же три узла.
    assert alert.DEFAULT_AGENTS in environment["HEALTH_AGENTS"]
    assert service["healthcheck"]["test"][1].endswith("container_alert.py --check")
    assert "profiles" not in service and "depends_on" not in service
    for pi in ("main", "vision"):
        assert "health-alert" not in _services(pi), "сторож один: второй дал бы двойные сообщения"


def test_health_scripts_use_only_the_standard_library():
    # Скрипты монтируются томом в образ, собранный для другого: стороннего пакета там может не быть.
    allowed = {
        "__future__",
        "alert_rules",
        "http",
        "json",
        "os",
        "re",
        "socket",
        "sys",
        "time",
        "typing",
        "urllib",
    }
    for name in ("alert_rules.py", "container_agent.py", "container_alert.py"):
        for line in (HEALTH_DIR / name).read_text(encoding="utf-8").splitlines():
            if line.startswith(("import ", "from ")):
                module = line.split()[1].split(".")[0]
                assert module in allowed, f"{name}: {line}"
