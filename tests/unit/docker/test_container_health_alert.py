"""#5261: сторож контейнеров — сообщение владельцу, когда контейнер красный дольше пяти минут, без спама.

Логика порогов и склейки — чистый модуль ``alert_rules``; сеть, часы и диск здесь подменены.
"""

from __future__ import annotations

import json
import sys
import threading
import urllib.request
from http.server import ThreadingHTTPServer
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
    container_id=None,
):
    """Запись снимка агента. Без ``container_id`` — как от агента до #5392: поля ``id`` в записи нет."""
    record = {
        "name": name,
        "state": state,
        "health": health,
        "reason": reason,
        "exit_code": exit_code,
        "started_at": started_at,
        "restart_count": restart_count,
        "restart_policy": restart_policy,
    }
    if container_id is not None:
        record["id"] = container_id
    return record


def snap(host, *containers, hil=False, boot_id=None, board=None):
    """Снимок агента. Без ``boot_id`` — как от агента до #5392, без ``board`` — как до #5409."""
    snapshot = {"host": host, "project": host, "time": 0.0, "hil_locked": hil, "containers": list(containers)}
    if boot_id is not None:
        snapshot["boot_id"] = boot_id
    if board is not None:
        snapshot["board"] = board
    return snapshot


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

    def set(self, host, *containers, hil=False, boot_id=None, board=None):
        self.snapshots[host] = snap(host, *containers, hil=hil, boot_id=boot_id, board=board)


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


BOOT_1, BOOT_2 = "ee323176-1feb-4981-a073-cc81f5798244", "0b6f3c1e-7a52-4a1d-9d0e-5f1c2b3a4d5e"


def test_reboot_and_deploy_in_a_row_are_not_a_restart_loop():
    # #5392, 10.12.2026 08:34–08:48Z: мягкая перезагрузка платы и деплой подряд — сторож написал «по кругу»
    # про 15 исправных контейнеров. Перезагрузка и пересоздание деплоем — действия оператора, не круг.
    robot = Robot()
    robot.set("sound", box("voice-assistant", container_id="aaa", started_at="2026-12-10T08:00:00Z"), boot_id=BOOT_1)
    robot.run(60)
    robot.snapshots["sound"] = None  # плата перезагружается: агент молчит
    robot.run(90)
    robot.set("sound", box("voice-assistant", container_id="aaa", started_at="2026-12-10T08:35:10Z"), boot_id=BOOT_2)
    robot.run(30)
    assert robot.state["containers"]["sound/voice-assistant"]["starts"] == [], "первый старт после перезагрузки"
    robot.run(5 * 60)
    # Деплой: compose down и up -d создают контейнер заново. Три деплоя за десять минут — три новых контейнера.
    for container_id, started_at in (("bbb", "08:42:00"), ("ccc", "08:44:00"), ("ddd", "08:46:00")):
        robot.set(
            "sound",
            box("voice-assistant", container_id=container_id, started_at=f"2026-12-10T{started_at}Z"),
            boot_id=BOOT_2,
        )
        robot.run(120)
    assert robot.state["containers"]["sound/voice-assistant"]["starts"] == [], "пересоздание деплоем"
    robot.run(3600)
    assert robot.sent == []


def test_first_start_after_reboot_is_not_counted_even_when_the_agent_answers_first():
    # После перезагрузки агент отвечает раньше, чем docker запустил остальные контейнеры: первый снимок новой
    # загрузки показывает контейнер ещё остановленным, второй — запущенным. Это первый старт загрузки, не перезапуск.
    robot = Robot()
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T07:00:00Z"), boot_id=BOOT_1)
    robot.run(60)
    robot.set(
        "vision",
        box("oak-d", container_id="aaa", started_at="2026-12-10T07:00:00Z", state="exited", exit_code=255),
        boot_id=BOOT_2,
    )
    robot.run(30)
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T08:12:00Z"), boot_id=BOOT_2)
    robot.run(30)
    assert robot.state["containers"]["vision/oak-d"]["starts"] == []
    # 08:15Z: oak-d дал кадр со второго запуска. Два перезапуска того же контейнера в эту загрузку — ещё не круг.
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T08:13:00Z"), boot_id=BOOT_2)
    robot.run(60)
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T08:14:00Z"), boot_id=BOOT_2)
    robot.run(60)
    assert robot.sent == []
    # Третий перезапуск за десять минут — круг: тот же контейнер, та же загрузка.
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T08:15:00Z"), boot_id=BOOT_2)
    robot.run(60)
    assert len(robot.sent) == 1 and "Vision / oak-d — перезапускается по кругу: стартов 3 за 10 мин" in robot.sent[0]


def test_same_container_restarting_in_one_boot_is_still_a_loop():
    # Настоящий круг: docker перезапускает один и тот же контейнер (политика перезапуска), плата не перезагружалась.
    robot = Robot()
    for attempt in range(5):
        robot.set(
            "vision",
            box(
                "oak-d",
                container_id="aaa",
                health="starting",
                started_at=f"2026-12-07T16:0{attempt}:00Z",
                restart_count=attempt,
            ),
            boot_id=BOOT_1,
        )
        robot.run(60)
    loops = [message for message in robot.sent if "перезапускается по кругу" in message]
    assert len(loops) == 1, robot.sent
    assert "Vision / oak-d — перезапускается по кругу: стартов 3 за 10 мин" in loops[0]


def test_state_saved_before_ids_does_not_count_the_upgrade_deploy_as_a_start():
    # Состояние записал сторож до #5392: в записи контейнера нет container_id и boot_id. Деплой этой правки
    # создаёт контейнер заново — что было до него, неизвестно, старт не считается. Дальше счёт обычный.
    robot = Robot()
    robot.run(60)
    record = robot.state["containers"]["vision/oak-d"]
    del record["container_id"], record["boot_id"]
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T10:17:00Z"), boot_id=BOOT_1)
    robot.run(60)
    assert record["starts"] == [] and record["container_id"] == "aaa" and record["boot_id"] == BOOT_1
    robot.set("vision", box("oak-d", container_id="aaa", started_at="2026-12-10T10:19:00Z"), boot_id=BOOT_1)
    robot.run(30)
    assert len(record["starts"]) == 1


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


# --- площадка на katana (#6302, ADR-0178) ----------------------------------------------------------------------


class RobotAndSite(Robot):
    """Робот и стек площадки на katana: четвёртый агент, узел ``site``."""

    def __init__(self):
        super().__init__()
        self.snapshots["site"] = snap("site", box("rob-box-quest-site"), box("zenoh-site-router"))
        self.agents = {host: f"http://{host}" for host in self.snapshots}


UNHEALTHY_CONSOLE = box("rob-box-quest-site", health="unhealthy", reason="healthz: robot not heard 75 s")


def test_site_container_is_reported_as_the_site_not_the_robot():
    robot = RobotAndSite()
    robot.run(60)
    robot.set("site", UNHEALTHY_CONSOLE, box("zenoh-site-router"))
    robot.run(4 * 60 + 30)
    assert robot.sent == []
    robot.run(60)
    assert len(robot.sent) == 1
    assert robot.sent[0].startswith("🔴 Сторож: на площадке красное")
    assert "Площадка / rob-box-quest-site — красный 5 мин: unhealthy: healthz: robot not heard 75 s" in robot.sent[0]
    robot.set("site", box("rob-box-quest-site"), box("zenoh-site-router"))
    robot.run(3 * 60)
    assert len(robot.sent) == 2 and "Площадка / rob-box-quest-site — был красным" in robot.sent[1]


def test_silent_site_agent_is_the_site_not_a_pi():
    robot = RobotAndSite()
    robot.run(60)
    robot.snapshots["site"] = None
    robot.run(5 * 60 + 30)
    assert len(robot.sent) == 1
    assert robot.sent[0] == "🔴 Сторож: на площадке красное\nПлощадка не отвечает 5 мин: агент здоровья недоступен"
    robot.set("site", box("rob-box-quest-site"), box("zenoh-site-router"))
    robot.run(60)
    assert len(robot.sent) == 2 and "Площадка снова отвечает" in robot.sent[1]


def test_robot_and_site_red_together_share_one_message():
    robot = RobotAndSite()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.set("site", UNHEALTHY_CONSOLE, box("zenoh-site-router"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    assert robot.sent[0].startswith("🔴 Сторож: на роботе и площадке красное")
    assert "Main / nav2" in robot.sent[0] and "Площадка / rob-box-quest-site" in robot.sent[0]


def test_hil_lock_on_main_does_not_silence_the_site():
    # Стенд HIL гасит контейнеры робота, а консоль площадки не трогает: её беда под замком — настоящая.
    robot = RobotAndSite()
    robot.run(60)
    robot.set("main", box("nav2"), box("rtabmap", state="exited", exit_code=0), hil=True)
    robot.set("site", UNHEALTHY_CONSOLE, box("zenoh-site-router"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1
    assert robot.sent[0].startswith("🔴 Сторож: на площадке красное")
    assert "rtabmap" not in robot.sent[0]


def test_robot_only_message_keeps_its_old_header():
    robot = RobotAndSite()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.run(6 * 60)
    assert len(robot.sent) == 1 and robot.sent[0].startswith("🔴 Сторож: на роботе красное\n")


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
        monotonic=lambda: clock["t"],  # монотонные часы идут вместе с часами платы: шагов нет
    )
    assert code == 0
    assert len(sent) == 1 and "Main / nav2" in sent[0]
    assert json.loads(state_path.read_text(encoding="utf-8"))["containers"]["main/nav2"]["alerted"] is True
    assert "такт упал" in capsys.readouterr().out


# --- часы платы шагают (платы без RTC) -------------------------------------------------------------------------


class World:
    """Подменные часы платы, монотонные часы и снимки для ``alert.run``: такт — 30 с, как в сторожe."""

    def __init__(self, wall=T0):
        self.wall = wall
        self.steady = 500.0
        self.tick = 0
        self.sent: list[str] = []
        self.checkpoints: dict[int, list[str]] = {}
        self.snapshots = {
            "main": snap("main", box("nav2", container_id="n1"), box("rtabmap", container_id="r1"), boot_id=BOOT_1),
            "vision": snap("vision", box("oak-d", container_id="o1"), boot_id=BOOT_1),
            "sound": snap("sound", box("telegram-bot", container_id="t1"), boot_id=BOOT_1),
        }

    def pass_time(self, seconds=TICK):
        self.wall += seconds
        self.steady += seconds
        self.tick += 1


def drive(world, state_path, ticks, before_tick=lambda world: None):
    """Один запуск сторожа на ``ticks`` тактов. ``before_tick`` меняет мир перед тактом ``world.tick``."""

    def clock():
        before_tick(world)
        world.checkpoints[world.tick] = list(world.sent)
        return world.wall

    agents = {host: f"http://{host}" for host in world.snapshots}
    code = alert.run(
        agents,
        str(state_path),
        lambda text: world.sent.append(text) or True,
        fetch=lambda url: world.snapshots[url.removeprefix("http://")],
        clock=clock,
        sleep=world.pass_time,
        ticks=ticks,
        monotonic=lambda: world.steady,
    )
    assert code == 0
    world.pass_time()  # сторож остановлен; до следующего запуска проходит такт


def test_clock_step_after_power_on_does_not_report_a_booting_pi(tmp_path, capsys):
    # #5392, 10.12.2026 08:10Z: после включения Sound Pi стартовал с часами из прошлого, Vision Pi ещё
    # загружался. chrony перевёл часы на 1416,5 часа вперёд — сторож написал «Vision Pi не отвечает 1416 ч 34 мин».
    behind = 1416.5 * 3600
    world = World(wall=T0 - behind)
    world.snapshots["vision"] = None

    def before_tick(world):
        if world.tick == 3:
            world.wall += behind  # chrony сверил часы платы
        if world.tick == 6:
            world.snapshots["vision"] = snap("vision", box("oak-d", container_id="o1"), boot_id=BOOT_2)

    drive(world, tmp_path / "alert_state.json", ticks=40, before_tick=before_tick)
    assert world.sent == []
    assert "часы платы шагнули на +5099400 с" in capsys.readouterr().out


def test_silent_pi_is_reported_after_five_real_minutes_across_a_clock_step(tmp_path):
    # Шаг часов вперёд не приближает сообщение, шаг назад его не отменяет: считаются настоящие минуты.
    for step in (90.0, -3600.0):
        world = World()
        world.snapshots["vision"] = None

        def before_tick(world, step=step):
            if world.tick == 4:
                world.wall += step

        state_path = tmp_path / f"alert_state_{int(step)}.json"
        drive(world, state_path, ticks=13, before_tick=before_tick)
        assert world.checkpoints[10] == [], f"шаг {step}: сообщение ушло раньше пяти минут"
        assert len(world.sent) == 1, world.sent
        assert "Vision Pi не отвечает 5 мин: агент здоровья недоступен" in world.sent[0]


def test_small_clock_correction_is_not_a_step(tmp_path, capsys):
    # chrony правит малую разницу плавно: секунды за такт — не шаг, отметки не трогаются.
    world = World()
    world.snapshots["vision"] = None

    def before_tick(world):
        if world.tick in (2, 5):
            world.wall += 4.0

    drive(world, tmp_path / "alert_state.json", ticks=8, before_tick=before_tick)
    assert "часы платы шагнули" not in capsys.readouterr().out


def test_restart_with_the_board_clock_behind_the_saved_state_keeps_the_watchdog_working(tmp_path):
    # Плата без RTC и без сохранённого времени включается с часами из прошлого. Состояние на диске записано
    # по верным часам: его отметки «в будущем». Без перевода отметок пауза между красными сообщениями
    # (last_red_message) держала бы сторожа немым, пока часы не догонят, а после шага chrony — ещё дольше.
    state_path = tmp_path / "alert_state.json"
    world = World()
    world.snapshots["main"] = snap("main", UNHEALTHY_NAV2, box("rtabmap", container_id="r1"), boot_id=BOOT_1)
    drive(world, state_path, ticks=13)
    assert len(world.sent) == 1 and "Main / nav2 — красный 5 мин" in world.sent[0]

    behind = 59 * 86400.0
    world.wall -= behind  # питание выключили и включили: часы платы из прошлого
    world.snapshots["main"] = snap("main", UNHEALTHY_NAV2, box("rtabmap", container_id="r1"), boot_id=BOOT_2)

    def before_tick(world):
        if world.tick == 16:
            world.wall += behind  # chrony сверил часы
        if world.tick == 18:  # новая неисправность уже по верным часам
            world.snapshots["main"] = snap(
                "main",
                UNHEALTHY_NAV2,
                box("rtabmap", container_id="r1", health="unhealthy", reason="rtabmap: нет одометрии"),
                boot_id=BOOT_2,
            )

    drive(world, state_path, ticks=20, before_tick=before_tick)
    assert len(world.sent) == 2, world.sent
    assert "Main / nav2" not in world.sent[1], "о красном nav2 сказано до выключения"
    assert "Main / rtabmap — красный 5 мин: unhealthy: rtabmap: нет одометрии" in world.sent[1]


def test_restart_does_not_join_two_brief_reds_into_five_minutes(tmp_path):
    # #5392, 10.12.2026 11:00–11:06Z. Деплой: контейнеры Sound Pi секунду стоят created, сторож запущен этим же
    # деплоем и записал состояние на первом такте. Через пять минут мягкая перезагрузка Sound Pi: на первом
    # такте после загрузки контейнеры снова created. Сторож написал «красный 5 мин: не работает: created».
    state_path = tmp_path / "alert_state.json"
    world = World()
    drive(world, state_path, ticks=3)
    world.snapshots["sound"] = snap("sound", box("telegram-bot", container_id="t2", state="created"), boot_id=BOOT_1)
    drive(world, state_path, ticks=1)
    assert world.sent == []
    world.pass_time(270)  # контейнер давно работает, но сторожа остановили раньше, чем он записал это на диск
    world.snapshots["sound"] = snap("sound", box("telegram-bot", container_id="t3", state="created"), boot_id=BOOT_2)
    start = world.tick

    def before_tick(world):
        if world.tick == start + 1:
            world.snapshots["sound"] = snap("sound", box("telegram-bot", container_id="t3"), boot_id=BOOT_2)

    drive(world, state_path, ticks=12, before_tick=before_tick)
    assert world.sent == []


def test_unreported_red_is_counted_from_the_restart(tmp_path):
    # Сторожа перезапустили, когда nav2 был красным три минуты и о нём ещё не сказано. Время без сторожа красным
    # не считается: сообщение приходит через пять минут наблюдения после запуска — не раньше и не позже.
    state_path = tmp_path / "alert_state.json"
    world = World()
    world.snapshots["main"] = snap("main", UNHEALTHY_NAV2, box("rtabmap", container_id="r1"), boot_id=BOOT_1)
    drive(world, state_path, ticks=6)
    assert world.sent == []
    start = world.tick
    drive(world, state_path, ticks=13)
    assert world.checkpoints[start + 10] == [], "сообщение раньше пяти минут наблюдения"
    assert len(world.sent) == 1 and "Main / nav2 — красный 5 мин" in world.sent[0]


def test_unreported_pi_silence_does_not_survive_a_restart(tmp_path):
    # То же для узла: агент молчал на первом такте (его пересоздавал деплой), через пять минут сторож запущен
    # снова, и на первом такте узел опять молчит (плата загружается). Два мгновения — не «не отвечает 5 мин».
    state_path = tmp_path / "alert_state.json"
    world = World()
    drive(world, state_path, ticks=2)
    vision = world.snapshots["vision"]
    world.snapshots["vision"] = None
    drive(world, state_path, ticks=1)
    world.snapshots["vision"] = vision
    world.pass_time(270)
    world.snapshots["vision"] = None
    start = world.tick

    def before_tick(world):
        if world.tick == start + 1:
            world.snapshots["vision"] = vision

    drive(world, state_path, ticks=12, before_tick=before_tick)
    assert world.sent == []


def test_resume_keeps_what_was_already_said():
    robot = Robot()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.snapshots["vision"] = None
    robot.run(6 * 60)
    assert len(robot.sent) == 1 and "Main / nav2" in robot.sent[0] and "Vision Pi не отвечает" in robot.sent[0]
    robot.set("sound", box("telegram-bot", health="unhealthy", reason="нет связи с Bot API"))
    robot.snapshots["main"] = None
    robot.run(60)
    before = json.loads(json.dumps(robot.state))
    rules.resume(robot.state)

    assert robot.state["containers"]["main/nav2"] == before["containers"]["main/nav2"], "о nav2 уже сказано"
    assert robot.state["hosts"]["vision"] == before["hosts"]["vision"], "о Vision Pi уже сказано"
    bot = robot.state["containers"]["sound/telegram-bot"]
    assert before["containers"]["sound/telegram-bot"]["red_since"] is not None
    assert bot["red_since"] is None and bot["reason"] == "" and bot["alerted"] is False
    assert before["hosts"]["main"]["down_since"] is not None
    assert robot.state["hosts"]["main"]["down_since"] is None and robot.state["hosts"]["main"]["down_alerted"] is False


def test_shift_clock_moves_every_timestamp_and_keeps_the_flags():
    robot = Robot()
    robot.set("main", UNHEALTHY_NAV2, box("rtabmap"))
    robot.snapshots["vision"] = None
    robot.run(6 * 60)
    robot.set("sound", box("telegram-bot", started_at="2026-12-07T16:00:00Z", restart_count=1))
    robot.run(30)
    robot.state["saved_at"] = robot.now
    before = json.loads(json.dumps(robot.state))
    rules.shift_clock(robot.state, 1000.0)

    nav2, old_nav2 = robot.state["containers"]["main/nav2"], before["containers"]["main/nav2"]
    for field in ("first_seen", "last_seen", "red_since", "alerted_red_since"):
        assert nav2[field] == old_nav2[field] + 1000.0, field
    assert nav2["incidents"] == [moment + 1000.0 for moment in old_nav2["incidents"]] and nav2["incidents"]
    assert nav2["green_since"] is None and nav2["alerted"] is True and nav2["reason"] == old_nav2["reason"]
    bot, old_bot = robot.state["containers"]["sound/telegram-bot"], before["containers"]["sound/telegram-bot"]
    assert bot["starts"] == [moment + 1000.0 for moment in old_bot["starts"]] and len(bot["starts"]) == 1
    assert bot["green_since"] == old_bot["green_since"] + 1000.0
    assert robot.state["hosts"]["vision"]["down_since"] == before["hosts"]["vision"]["down_since"] + 1000.0
    assert robot.state["hosts"]["vision"]["down_alerted"] is True
    assert robot.state["hosts"]["main"]["down_since"] is None
    assert robot.state["last_red_message"] == before["last_red_message"] + 1000.0
    assert robot.state["last_green_message"] is None
    assert robot.state["saved_at"] == before["saved_at"] + 1000.0
    # Отсчёты не изменились: то, что было пора сказать до шага, пора и после него — и ничего сверх того.
    assert rules.due(robot.state, robot.now + 1000.0) == rules.due(before, robot.now)


# --- сторож: окружение и healthcheck --------------------------------------------------------------------------


def test_agents_are_parsed_from_environment_string():
    assert alert.parse_agents(alert.DEFAULT_AGENTS) == {
        "main": "http://10.1.1.10:9108",
        "vision": "http://10.1.1.21:9108",
        "sound": "http://10.1.1.22:9108",
        "site": "http://192.168.2.122:9108",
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
    return {
        "Id": "3f5accc2d19bc9ff2a819d0dc78eae1d6f3735ef2cf41fb7a16090872b8f5c41",
        "Name": f"/{name}",
        "State": state,
        "RestartCount": 2,
        "HostConfig": {"RestartPolicy": {"Name": policy}},
    }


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

    result = agent.snapshot("main", "main", get=get, now=lambda: 5.0, boot_id=lambda: "boot-1")
    assert result["host"] == "main" and result["hil_locked"] is False and result["time"] == 5.0
    assert result["boot_id"] == "boot-1"
    assert result["containers"] == [
        {
            "name": "nav2",
            "id": "3f5accc2d19b",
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


def test_agent_reads_the_boot_id_of_the_board(tmp_path):
    boot_file = tmp_path / "boot_id"
    boot_file.write_text("ee323176-1feb-4981-a073-cc81f5798244\n", encoding="ascii")
    assert agent.read_boot_id(str(boot_file)) == "ee323176-1feb-4981-a073-cc81f5798244"
    # Файла нет — пустая строка: сторож считает старты по-старому, агент не падает.
    assert agent.read_boot_id(str(tmp_path / "missing")) == ""
    assert agent.BOOT_ID_PATH == "/proc/sys/kernel/random/boot_id"
    assert agent.describe({"Name": "/nav2"})["id"] == ""


# --- сторож: жар и питание платы (#5409) ------------------------------------------------------------------------


def board(temp, under_voltage=False, fan=(4, 4)):
    """Блок платы снимка агента (``container_agent.read_board``)."""
    record = {"temp_c": temp, "under_voltage": under_voltage}
    if fan:
        record["fan_state"], record["fan_state_max"] = fan
    return record


def test_hot_board_for_five_minutes_gives_one_message_and_cooling_one_more():
    robot = Robot()
    robot.run(60)
    robot.set("main", box("nav2"), box("rtabmap"), board=board(81.5))
    robot.run(4 * 60 + 30)
    assert robot.sent == []
    robot.run(60)
    assert robot.sent == ["🔴 Сторож: на роботе красное\nMain Pi — горячо 5 мин: 81.5 °C, вентилятор 4/4"]
    robot.run(3600)
    assert len(robot.sent) == 1
    # Между порогами (75–80 °C) плата не «остыла»: зазор против мигания.
    robot.set("main", box("nav2"), box("rtabmap"), board=board(77.0))
    robot.run(600)
    assert len(robot.sent) == 1
    robot.set("main", box("nav2"), box("rtabmap"), board=board(70.0, fan=(2, 4)))
    robot.run(90)
    assert len(robot.sent) == 1
    robot.run(60)
    assert robot.sent[1] == "🟢 Сторож: вернулось\nMain Pi остыла: 70.0 °C, вентилятор 2/4"


def test_short_heat_is_silent_and_wobbling_on_the_threshold_still_counts():
    robot = Robot()
    robot.set("vision", box("oak-d"), board=board(80.4, fan=(3, 4)))
    robot.run(4 * 60)
    robot.set("vision", box("oak-d"), board=board(73.0, fan=(3, 4)))
    robot.run(3600)
    assert robot.sent == []
    # 79–81 °C: ниже 80 жар не кончается (кончается ниже 75), выше — горячо сейчас.
    for _ in range(6):
        robot.set("vision", box("oak-d"), board=board(79.2, fan=(3, 4)))
        robot.run(30)
        robot.set("vision", box("oak-d"), board=board(80.6, fan=(3, 4)))
        robot.run(30)
    assert robot.sent == ["🔴 Сторож: на роботе красное\nVision Pi — горячо 5 мин: 80.6 °C, вентилятор 3/4"]


def test_sagging_power_is_not_heat():
    robot = Robot()
    robot.set("sound", box("telegram-bot"), boot_id="boot-1", board=board(76.0, under_voltage=True, fan=None))
    robot.run(3600)
    assert not any("горячо" in message for message in robot.sent)
    assert len(robot.sent) == 1 and "просадка питания" in robot.sent[0]


def test_under_voltage_is_said_once_per_boot():
    robot = Robot()
    sagged = board(60.0, under_voltage=True, fan=None)
    robot.set("sound", box("telegram-bot"), boot_id="boot-1", board=sagged)
    robot.run(30)
    assert robot.sent == [
        "🔴 Сторож: на роботе красное\n"
        "Sound Pi — просадка питания (60.0 °C, просадка питания): проверь блок питания и провод; "
        "до перезагрузки платы больше о ней не скажу"
    ]
    # Просадка мигает: прошла и вернулась — второе сообщение ничего не добавит.
    robot.set("sound", box("telegram-bot"), boot_id="boot-1", board=board(60.0, fan=None))
    robot.run(3600)
    robot.set("sound", box("telegram-bot"), boot_id="boot-1", board=sagged)
    robot.run(24 * 3600)
    assert len(robot.sent) == 1, "в одну загрузку — одно сообщение"
    robot.set("sound", box("telegram-bot"), boot_id="boot-2", board=sagged)
    robot.run(30)
    assert len(robot.sent) == 2 and "просадка питания" in robot.sent[1]
    # Агент без boot_id (старый) — сказать «раз на загрузку» нельзя, молчим.
    old = Robot()
    old.set("sound", box("telegram-bot"), board=sagged)
    old.run(3600)
    assert old.sent == []


def test_heat_is_heard_under_hil_and_old_agents_say_nothing_about_the_board():
    robot = Robot()
    robot.set("main", box("nav2"), box("rtabmap"), hil=True, board=board(82.0))
    robot.run(5 * 60 + 30)
    assert robot.sent == ["🔴 Сторож: на роботе красное\nMain Pi — горячо 5 мин: 82.0 °C, вентилятор 4/4"]
    quiet = Robot()  # снимки без блока board, как от агента до #5409
    quiet.run(24 * 3600)
    assert quiet.sent == []
    assert rules.describe_board({}) == "нет данных"


def test_silent_board_is_not_hot_and_resume_and_clock_step_keep_heat_honest():
    state = rules.new_state()
    rules.observe(state, {"main": snap("main", board=board(85.0))}, T0)
    rules.observe(state, {"main": None}, T0 + 30)
    assert state["hosts"]["main"]["hot_now"] is False, "о молчащей плате скажет «не отвечает», а не «горячо»"
    rules.resume(state)
    assert state["hosts"]["main"]["hot_since"] is None, "о жаре ещё не сказано — отсчёт заново"
    rules.observe(state, {"main": snap("main", board=board(85.0))}, T0 + 60)
    rules.shift_clock(state, 3600.0)
    assert state["hosts"]["main"]["hot_since"] == T0 + 60 + 3600.0


def test_agent_board_block_reaches_the_rules():
    get = lambda path: []  # noqa: E731
    snapshot = agent.snapshot("main", "main", get=get, boot_id=lambda: "boot-1", board=lambda: board(83.0))
    state = rules.new_state()
    rules.observe(state, {"main": snapshot}, T0)
    rules.observe(state, {"main": snapshot}, T0 + rules.ALERT_AFTER_S)
    assert rules.due(state, T0 + rules.ALERT_AFTER_S)["hot"] == ["main"]


# --- плата: температура, вентилятор, просадка питания (#5409) ---------------------------------------------------


def _sysfs(root, files):
    """Подменный sysfs: ``{"class/thermal/thermal_zone0/temp": "71600"}`` → файлы под ``root``."""
    for relative, content in files.items():
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content + "\n", encoding="ascii")
    return str(root)


# Снято с плат 21.12 09:12Z (только чтение sysfs): Vision — ядро 6.8, вентилятор на ступени 3 из 4.
VISION_SYSFS = {
    "class/thermal/thermal_zone0/type": "cpu-thermal",
    "class/thermal/thermal_zone0/temp": "73800",
    "class/thermal/cooling_device0/type": "pwm-fan",
    "class/thermal/cooling_device0/cur_state": "3",
    "class/thermal/cooling_device0/max_state": "4",
    "class/hwmon/hwmon0/name": "cpu_thermal",
    "class/hwmon/hwmon0/temp1_input": "72700",
    "class/hwmon/hwmon2/name": "pwmfan",
    "class/hwmon/hwmon2/fan1_input": "9520",
    "class/hwmon/hwmon3/name": "rpi_volt",
    "class/hwmon/hwmon3/in0_lcrit_alarm": "0",
    # Слово прошивки на плате есть, но агенту читать его нельзя (см. тест ниже).
    "devices/platform/soc/soc:firmware/get_throttled": "0",
}


def test_agent_reads_board_temperature_fan_and_voltage_alarm(tmp_path):
    board = agent.read_board(_sysfs(tmp_path, VISION_SYSFS))
    assert board == {"temp_c": 73.8, "fan_state": 3, "fan_state_max": 4, "fan_rpm": 9520, "under_voltage": False}
    assert agent.SYS_ROOT == "/sys"


def test_agent_never_reads_the_deprecated_firmware_word(tmp_path, monkeypatch):
    # 21.12: первое чтение get_throttled после загрузки — WARNING ядра со стеком и taint «W» на всех трёх платах.
    opened = []
    original = agent._read_sys

    def recording(path):
        opened.append(path)
        return original(path)

    monkeypatch.setattr(agent, "_read_sys", recording)
    agent.read_board(_sysfs(tmp_path, VISION_SYSFS))
    assert opened and not any(path.endswith("get_throttled") for path in opened)


def test_agent_on_main_picks_the_fan_and_the_voltage_alarm(tmp_path):
    # Main: первый cooling_device — не вентилятор, а PCIe; rpi_volt — hwmon3, просадка была за последний опрос.
    root = _sysfs(
        tmp_path,
        {
            "class/thermal/thermal_zone0/type": "cpu-thermal",
            "class/thermal/thermal_zone0/temp": "71600",
            "class/thermal/cooling_device0/type": "PCIe_Port_Link_Speed_0002:00:00.0",
            "class/thermal/cooling_device0/cur_state": "0",
            "class/thermal/cooling_device0/max_state": "1",
            "class/thermal/cooling_device1/type": "pwm-fan",
            "class/thermal/cooling_device1/cur_state": "3",
            "class/thermal/cooling_device1/max_state": "4",
            "class/hwmon/hwmon2/name": "pwmfan",
            "class/hwmon/hwmon2/fan1_input": "9273",
            "class/hwmon/hwmon3/name": "rpi_volt",
            "class/hwmon/hwmon3/in0_lcrit_alarm": "1",
        },
    )
    board = agent.read_board(root)
    assert board["fan_state"] == 3 and board["fan_state_max"] == 4 and board["fan_rpm"] == 9273
    assert board["under_voltage"] is True


def test_agent_board_without_fan_or_without_sysfs_is_partial_not_an_error(tmp_path):
    # Sound Pi: вентилятора нет — нет и полей fan_*; нет rpi_volt — нет поля under_voltage.
    sound = _sysfs(
        tmp_path / "sound",
        {"class/thermal/thermal_zone0/type": "cpu-thermal", "class/thermal/thermal_zone0/temp": "62800"},
    )
    assert agent.read_board(sound) == {"temp_c": 62.8}
    assert agent.read_board(str(tmp_path / "missing")) == {}
    # Мусор в файле — поле пропадает, агент не падает.
    broken = _sysfs(
        tmp_path / "broken",
        {
            "class/thermal/thermal_zone0/type": "cpu-thermal",
            "class/thermal/thermal_zone0/temp": "n/a",
            "class/hwmon/hwmon3/name": "rpi_volt",
            "class/hwmon/hwmon3/in0_lcrit_alarm": "zz",
        },
    )
    assert agent.read_board(broken) == {}


def test_board_line_for_loki():
    board = {"temp_c": 71.6, "fan_state": 3, "fan_state_max": 4, "fan_rpm": 9273, "under_voltage": False}
    load = {"mem_pct": 23, "load_1m": 3.32, "eth_kbps": (812, 2310), "wifi_kbps": (0, 0)}
    whole = {**board, **load, "containers": 15, "containers_bad": [], "logs_dropped": 0}
    assert agent.format_board(whole) == (
        "board: temp=71.6C fan=3/4 rpm=9273 undervoltage=0 mem=23% load=3.32 eth=812/2310kbps wifi=0/0kbps"
        " containers=15/15 logs_dropped=0"
    )
    whole.update(under_voltage=True, containers_bad=["nav2", "rtabmap"], logs_dropped=1200)
    assert agent.format_board(whole) == (
        "board: temp=71.6C fan=3/4 rpm=9273 undervoltage=1 mem=23% load=3.32 eth=812/2310kbps wifi=0/0kbps"
        " containers=13/15 bad=nav2,rtabmap logs_dropped=1200"
    )
    assert agent.format_board({}) == (
        "board: temp=- fan=- rpm=- undervoltage=- mem=- load=- eth=- wifi=- containers=- logs_dropped=-"
    )


def test_board_line_goes_to_the_log_every_minute(capsys):
    pauses = []
    agent.log_board_forever(read=lambda: {"temp_c": 70.0}, sleep=pauses.append, ticks=3)
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 3 and set(lines) == {agent.format_board({"temp_c": 70.0})}
    assert pauses == [agent.BOARD_LOG_EVERY_S] * 3 and agent.BOARD_LOG_EVERY_S == 60.0


# Снято с Main 23.12 11:42Z: первые строки /proc/meminfo и /proc/loadavg.
MAIN_PROC = {
    "meminfo": "MemTotal:       16355116 kB\nMemFree:         7456124 kB\nMemAvailable:   12596088 kB",
    "loadavg": "3.32 3.40 3.47 6/934 880404",
}


def _listed(name, state="running", status="Up 2 hours (healthy)", project="main"):
    """Запись списка docker ``/containers/json?all=1`` — только поля, которые читает агент."""
    return {"Names": [f"/{name}"], "State": state, "Status": status, "Labels": {agent.PROJECT_LABEL: project}}


def test_agent_reads_memory_and_load_of_the_whole_board(tmp_path):
    assert agent.read_load(_sysfs(tmp_path, MAIN_PROC)) == {"mem_pct": 23, "load_1m": 3.32}
    assert agent.read_load(str(tmp_path / "missing")) == {}
    broken = _sysfs(tmp_path / "broken", {"meminfo": "MemTotal: n/a", "loadavg": "-"})
    assert agent.read_load(broken) == {}
    assert agent.PROC_ROOT == "/proc"


def _card(name, received, sent, kind="1", real=True, wireless=False):
    """Сетевая карта в подменном sysfs: ``device`` есть только у настоящей, ``wireless`` — только у wifi."""
    base = f"class/net/{name}"
    files = {
        f"{base}/type": kind,
        f"{base}/statistics/rx_bytes": str(received),
        f"{base}/statistics/tx_bytes": str(sent),
    }
    if real:
        files[f"{base}/device/uevent"] = ""
    if wireless:
        files[f"{base}/wireless/status"] = ""
    return files


def test_agent_reads_real_network_cards_only(tmp_path):
    # Состав Main: провод, wifi, шина моторов (тип 280), мост и пара docker, петля.
    root = _sysfs(
        tmp_path,
        {
            **_card("eth0", 5_000_000, 9_000_000),
            **_card("wlan0", 1_000, 2_000, wireless=True),
            **_card("can0", 77, 88, kind="280"),
            **_card("docker0", 66, 55, real=False),
            **_card("veth1a2b", 44, 33, real=False),
            **_card("lo", 22, 11, kind="772", real=False),
        },
    )
    assert agent.read_traffic(root) == {"eth": (5_000_000, 9_000_000), "wifi": (1_000, 2_000)}
    assert agent.read_traffic(str(tmp_path / "missing")) == {}
    broken = _sysfs(tmp_path / "broken", _card("eth0", "n/a", 1))
    assert agent.read_traffic(broken) == {}


def test_traffic_is_the_average_since_the_previous_line():
    readings = [
        {"eth": (1_000_000, 2_000_000), "wifi": (500, 500)},
        {"eth": (7_000_000, 17_000_000), "wifi": (500, 8_000)},
        # Провод переподключился и считает с нуля; wifi пропал.
        {"eth": (10_000, 20_000)},
        {"eth": (760_000, 20_000), "wifi": (0, 0)},
    ]
    clock = iter([100.0, 160.0, 220.0, 280.0])
    rate = agent.TrafficRate(read=lambda: readings.pop(0), clock=lambda: next(clock))
    assert rate() == {}, "первой строке сравнить не с чем"
    assert rate() == {"eth_kbps": (800, 2000), "wifi_kbps": (0, 1)}
    assert rate() == {}
    assert rate() == {"eth_kbps": (100, 0)}


def test_agent_counts_containers_of_its_project_and_names_the_bad_ones():
    listed = [
        _listed("nav2", status="Up 2 hours (unhealthy)"),
        _listed("twist-mux"),
        _listed("lslidar", status="Up 2 hours"),  # проверки нет — работает, значит в порядке
        _listed("teleop", status="Up 5 seconds (health: starting)"),
        _listed("rtabmap", state="restarting", status="Restarting (1) 3 seconds ago"),
        _listed("zenoh-site-gateway", state="exited", status="Exited (1) 2 hours ago", project="site-gateway"),
        {"Names": ["/чужой"], "State": "exited", "Status": "Exited (0) 2 days ago", "Labels": None},
    ]
    assert agent.count_containers(listed, "main") == {"containers": 5, "containers_bad": ["nav2", "rtabmap"]}
    assert agent.count_containers([], "main") == {"containers": 0, "containers_bad": []}


# Снято с promtail 3.6.11 (опыт с обрывом связи 23.12): отбор — намеренный, остальное — потери.
PROMTAIL_METRICS = """# HELP logentry_dropped_lines_total A count of all log lines dropped
# TYPE logentry_dropped_lines_total counter
logentry_dropped_lines_total{reason="ratelimit_drop_stage"} 1.8e+03
logentry_dropped_lines_total{reason="rtabmap_statistics"} 303
logentry_dropped_lines_total{reason="ssh_session"} 70
logentry_dropped_lines_by_label_total{label_name="container",label_value="nav2"} 1800
promtail_dropped_entries_total{host="192.168.2.122:3100",reason="ingester_error",tenant=""} 0
promtail_dropped_entries_total{host="192.168.2.122:3100",reason="rate_limited",tenant=""} 25
promtail_sent_entries_total{host="192.168.2.122:3100"} 2781
"""


def test_agent_tells_lost_log_lines_from_the_ones_left_out_on_purpose():
    assert agent.lines_lost(PROMTAIL_METRICS) == 1825
    assert agent.lines_lost("") == 0


def test_board_line_survives_docker_and_promtail_being_down():
    def refuse(_path):
        raise ConnectionRefusedError("нет ответа")

    board = {"temp_c": 70.0}
    traffic = {"eth_kbps": (812, 2310)}
    state = agent.read_state(
        "main", lambda: traffic, get=refuse, fetch=refuse, board=lambda: board, load=lambda: {"load_1m": 1.0}
    )
    assert state == {"temp_c": 70.0, "load_1m": 1.0, **traffic}
    asked = []
    state = agent.read_state(
        "main",
        traffic=dict,
        get=lambda path: [_listed("nav2")],
        fetch=lambda url: asked.append(url) or PROMTAIL_METRICS,
        board=lambda: board,
        load=dict,
    )
    assert state == {"temp_c": 70.0, "containers": 1, "containers_bad": [], "logs_dropped": 1825}
    assert asked == ["http://127.0.0.1:9080/metrics"]
    assert board == {"temp_c": 70.0}, "блок board для сторожа остаётся прежним"


def test_agent_serves_board_alone_and_inside_the_snapshot():
    board = {"temp_c": 73.8, "under_voltage": False}
    handler = agent.make_handler("vision", "vision", "", get=lambda path: [], board=lambda: dict(board))
    server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        base = f"http://127.0.0.1:{server.server_address[1]}"
        with urllib.request.urlopen(f"{base}/board", timeout=5) as response:
            alone = json.loads(response.read().decode("utf-8"))
        with urllib.request.urlopen(f"{base}/containers", timeout=5) as response:
            whole = json.loads(response.read().decode("utf-8"))
    finally:
        server.shutdown()
        server.server_close()
    assert alone["host"] == "vision" and alone["board"] == board
    assert whole["board"] == board and whole["containers"] == []
    # Сторожу блок платы не мешает: снимок по-прежнему годен.
    assert isinstance(whole["containers"], list)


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


def test_site_runs_an_agent_for_the_site_stack():
    """Агент площадки живёт в стеке наблюдения katana и смотрит проект стека площадки — тот, что правит выкатка."""
    compose = yaml.safe_load((REPO / "docker" / "site" / "compose.site-logs.yaml").read_text(encoding="utf-8"))
    service = compose["services"]["health-agent-site"]
    environment = dict(item.split("=", 1) for item in service["environment"])
    assert environment["HEALTH_AGENT_HOST"] == "site"
    assert "site" in rules.SITE_TITLES
    follow = (REPO / "scripts" / "deploy" / "site_console_follow.py").read_text(encoding="utf-8")
    assert f'COMPOSE_PROJECT = "{environment["HEALTH_AGENT_PROJECT"]}"' in follow
    assert "HEALTH_AGENT_HIL_LOCK" not in environment, "стенд HIL площадку не гасит"
    # docker/site → docker/common/scripts: тот же код агента, что на Pi.
    assert "../common/scripts:/ros_scripts:ro" in service["volumes"]
    assert "/var/run/docker.sock:/var/run/docker.sock:ro" in service["volumes"]
    assert service["entrypoint"] == ["python3", "/ros_scripts/health/container_agent.py"]
    assert service["network_mode"] == "host" and service["restart"] == "unless-stopped"
    assert f"127.0.0.1:{agent.DEFAULT_PORT}/health" in service["healthcheck"]["test"][-1]
    # Сторож на Sound знает адрес площадки: по умолчанию и в коде, и в compose.
    sound = yaml.safe_load((REPO / "docker" / "sound" / "docker-compose.yaml").read_text(encoding="utf-8"))
    agents = [item for item in sound["services"]["health-alert"]["environment"] if item.startswith("HEALTH_AGENTS=")]
    assert f"site=http://192.168.2.122:{agent.DEFAULT_PORT}" in agents[0]


def test_health_scripts_use_only_the_standard_library():
    # Скрипты монтируются томом в образ, собранный для другого: стороннего пакета там может не быть.
    allowed = {
        "__future__",
        "alert_rules",
        "board_power",
        "concurrent",
        "http",
        "json",
        "money_watch",
        "os",
        "re",
        "socket",
        "sys",
        "threading",
        "time",
        "typing",
        "urllib",
    }
    for name in ("alert_rules.py", "board_power.py", "container_agent.py", "container_alert.py", "money_watch.py"):
        for line in (HEALTH_DIR / name).read_text(encoding="utf-8").splitlines():
            if line.startswith(("import ", "from ")):
                module = line.split()[1].split(".")[0]
                assert module in allowed, f"{name}: {line}"
