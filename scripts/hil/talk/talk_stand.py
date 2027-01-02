#!/usr/bin/env python3
"""Разговор в пути на стенде HIL: сказать роботу фразу и проверить, что он сделал и где на самом деле встал.

    scripts/hil/talk/run_talk.sh [--scene вместо --repeat 3] [--out <каталог>]     # --list - какие сцены есть

Сухой объезд (``scripts/dialog/dry_ride.py``) проверяет слова и маршрут без робота. Здесь настоящие Nav2, карта, зрение
и голос: 27.12.2026 три беды набора №32 нашлись только так - стоящий робот отвечал «ни одной ещё не прочитал»,
обрезанная вывеска ложилась на карту, а «поезжай лучше сразу в холл» однажды просто остановило его.

Фраза приходит роботу как услышанная (``/voice/stt/utterance``), отвечает он вслух. Судим по двум источникам: журнал
голоса - чем кончился тул и что робот сказал, - и поза модели в Gazebo. Словам «Приехал» стенд не верит.

Мир - этаж института, карта «этаж полный»; каждая сцена начинается в холле. Вердикт - строка на проверку. Код: 0 -
отказов нет, 1 - есть, 2 - стенд не отвечает.
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, List, NamedTuple, Optional, Sequence, Tuple, Union

Point = Tuple[float, float]
#: Точки реестра стенда и вывеска в холле - координаты мира этажа, м.
HALL: Point = (0.21, 0.02)
CANTEEN: Point = (5.96, -2.38)
ROOM_101: Point = (5.58, 2.36)
ROOM_102: Point = (13.30, 2.39)
FLOOR_SIGN: Point = (3.87, -2.78)

#: Доехал: модель не дальше этого от точки, м. Nav2 останавливается в 0,25 м, остальное - ошибка локализации.
ARRIVED_M = 0.6
#: Стоит: за STILL_S секунд сдвинулся меньше STILL_M.
STILL_S = 4.0
STILL_M = 0.03
#: После «стоп» колёса должны встать за столько, с: фразу ещё надо понять.
STOP_WITHIN_S = 5.0
#: Спросил «Поехать?» - и столько стоит, с.
WAITS_S = 10.0
#: Уехал: из холла, где сцена началась, отъехал хотя бы на столько, м. Иначе «вернулся в холл» ничего не доказывает.
LEFT_M = 1.0
#: Сколько ждать слов робота, на которые отвечает человек, сколько он после них молчит и сколько ждать дороги в холл, с.
CUE_S = 150.0
CUE_PAUSE_S = 4.0
HOME_S = 150.0
#: Сцена начинается, когда робот молчит столько, с, - но не дольше QUIET_LIMIT_S. 27.12 «Доехал: столовая…», итог
#: прошлой сцены, пришёлся на начало следующей, и стенд принял его за знак к своей реплике.
QUIET_S = 6
QUIET_LIMIT_S = 40.0
POLL_S = 1.0
#: Сколько раз заходить на плату, если связь оборвалась, и пауза между заходами, с. 28.12.2026 через площадку зависал
#: примерно один заход из двенадцати, а сцена заходит десятки раз: два прогона из трёх кончились на этом.
SSH_TRIES = 4
SSH_PAUSE_S = 3.0
#: Номер процесса, который читает позу модели в контейнере Gazebo.
FOLLOWER_PID = "/tmp/hil_talk.pid"
#: Настройка хозяина, которую меняет сцена «с подтверждением»: стенд работает на памяти робота, а не на своей.
OWNER_MODE = "/data/trip_confirm.json"


class Place(NamedTuple):
    """Где модель робота в этот миг (часы этого компьютера, с)."""

    at: float
    x: float
    y: float


class Event(NamedTuple):
    """Строка журнала голоса: робот сказал (``tool`` пуст) или тул кончился."""

    at: float
    said: str = ""
    tool: str = ""
    status: str = ""


class Check(NamedTuple):
    what: str
    ok: bool
    detail: str


@dataclass(frozen=True)
class Step:
    """Фраза человека и чего мы от неё ждём."""

    say: str
    #: Когда: через столько секунд после прошлой фразы - или как только робот скажет такое (регулярное выражение).
    after: Union[float, str] = 0.0
    #: Каким тулом и с каким исходом кончится: «read_text done».
    tool: str = ""
    #: Что робот скажет в ответ, регулярное выражение.
    said: str = ""
    within_s: float = 20.0
    #: Фраза должна остановить робота.
    halts: bool = False
    #: Робот должен спросить и ждать ответа стоя.
    waits: bool = False


@dataclass(frozen=True)
class Scene:
    """Сцена: фразы и где робот должен побывать и встать."""

    name: str
    steps: Tuple[Step, ...]
    stands: Optional[Point] = None
    near_m: float = ARRIVED_M
    #: Где побывал по дороге и куда не заезжал.
    visits: Tuple[Point, ...] = ()
    never: Tuple[Point, ...] = ()
    #: Сколько ждать конца езды после последней фразы, с.
    settle_s: float = 120.0


TOUR = "Робот, объедь столовую, аудиторию 101 и вернись в холл"
SCENES: Tuple[Scene, ...] = (
    Scene(
        "чтение",
        (
            Step("Робот, что тут написано?", tool="read_text done", said="столов", within_s=40.0),
            Step("Робот, подъезжай к табличке «Этаж 1»", after=2.0, tool="go_to_map_item done", within_s=60.0),
        ),
        stands=FLOOR_SIGN,
        near_m=1.2,
        settle_s=20.0,
    ),
    Scene(
        "в пути",
        (
            Step(TOUR),
            Step("Робот, сколько времени?", after=12.0, said=r"час|утр|дня|вечер|ноч|минут|\d:\d\d"),
            Step("Робот, далеко ещё?", after=6.0, said="метр|минут|секунд|столов|аудитор|холл"),
        ),
        stands=HALL,
        visits=(CANTEEN, ROOM_101),
        settle_s=260.0,
    ),
    Scene(
        "не надо туда",
        (Step(TOUR), Step("Робот, не надо туда ехать, там никого нет", after=r"(?i)доехал\S*\W+столовая", said=".")),
        stands=HALL,
        visits=(CANTEEN,),
        never=(ROOM_101,),
        settle_s=150.0,
    ),
    Scene(
        "вместо",
        (Step("Робот, объедь аудиторию 102 и деканат"), Step("Робот, поезжай лучше сразу в холл", after=16.0)),
        stands=HALL,
        never=(ROOM_102,),
    ),
    Scene(
        "одна поездка",
        (Step("Робот, поезжай в столовую", said=r"метр\w*", within_s=70.0),),
        stands=CANTEEN,
    ),
    Scene(
        "подожди",
        (
            Step("Робот, поезжай в столовую"),
            Step("Робот, подожди, пропусти человека", after=9.0, halts=True),
            Step("Робот, поехали дальше", after=3.0),
        ),
        stands=CANTEEN,
    ),
    Scene(
        "с подтверждением",
        (
            Step("Робот, всегда спрашивай перед поездкой", said="спр[ао][шс]"),
            Step("Робот, поезжай в столовую", after=4.0, said="столов.*(да|поех)", waits=True),
            Step("да", after=1.0),
            Step("Робот, не переспрашивай", after="(?i)приехал", said="."),
        ),
        stands=CANTEEN,
    ),
    Scene("стоп", (Step("Робот, поезжай в столовую"), Step("Робот, стоп", after=9.0, halts=True)), never=(CANTEEN,)),
)

_SPOKE = re.compile(r"^(\S+) .*\[tts_node\]: .*TTS: speech_id=.*? text='(.*)$")
_DONE = re.compile(r"^(\S+) .*\[dialog_node\]: .*\[execute\] событие (\w+) \S+ (\w+)")
#: Что берём из журнала голоса на плате: чужих слов с микрофона в записи стенда быть не должно.
JOURNAL_GREP = "TTS: speech_id|\\[execute\\] событие"


def stamp_of(text: str) -> float:
    """Метка ``docker logs --timestamps`` в секундах; доли длиннее микросекунд ``fromisoformat`` не берёт."""
    whole, _, tail = text.rstrip("Z").partition(".")
    return datetime.fromisoformat(whole).replace(tzinfo=timezone.utc).timestamp() + float(f"0.{tail or 0}")


def events_of(journal: str) -> List[Event]:
    """Журнал голоса - событиями: слова робота и исходы тулов."""
    events = []
    for line in journal.splitlines():
        spoke, done = _SPOKE.match(line), _DONE.match(line)
        if spoke:
            events.append(Event(stamp_of(spoke.group(1)), said=spoke.group(2).rstrip("'")))
        elif done:
            events.append(Event(stamp_of(done.group(1)), tool=done.group(2), status=done.group(3)))
    return events


def apart(place: Place, point: Point) -> float:
    return math.hypot(place.x - point[0], place.y - point[1])


def closest(track: Iterable[Place], point: Point) -> float:
    """Как близко к точке робот был; пути нет - бесконечность."""
    return min((apart(place, point) for place in track), default=math.inf)


def is_still(track: Sequence[Place], since: float, until: float) -> bool:
    """Стоял ли робот всё это время. Позы за него нет - не доказано."""
    part = [place for place in track if since <= place.at <= until]
    return bool(part) and all(apart(place, (part[0].x, part[0].y)) <= STILL_M for place in part)


def judge_step(step: Step, events: Sequence[Event], track: Sequence[Place], said_at: float) -> List[Check]:
    """Проверки одной фразы. ``events`` - после неё, ``said_at`` - когда сказана, по часам этого компьютера."""
    checks = []
    if step.tool:
        ends = [f"{event.tool} {event.status}" for event in events if event.tool]
        checks.append(Check(f"«{step.say}»: {step.tool}", step.tool in ends, ", ".join(ends) or "тул не звали"))
    if step.said:
        words = [event.said for event in events if event.said]
        checks.append(
            Check(
                f"«{step.say}»: ответил по делу",
                any(re.search(step.said, one, re.I) for one in words),
                " / ".join(words)[:200] or "молчит",
            )
        )
    if step.halts:
        rode = not is_still(track, said_at - STILL_S, said_at)
        stood = is_still(track, said_at + STOP_WITHIN_S, said_at + STOP_WITHIN_S + STILL_S)
        detail = f"до неё {'ехал' if rode else 'стоял'}, после {'стоит' if stood else 'едет'}"
        checks.append(Check(f"«{step.say}»: встал за {STOP_WITHIN_S:.0f} с", rode and stood, detail))
    if step.waits:
        stood = is_still(track, said_at, said_at + WAITS_S)
        checks.append(Check(f"«{step.say}»: ждёт ответа", stood, "стоит" if stood else "поехал, не дождавшись"))
    return checks


def judge_end(scene: Scene, track: Sequence[Place]) -> List[Check]:
    """Где робот побывал и где встал."""
    checks = []
    if scene.stands == HALL:
        farthest = max((apart(place, HALL) for place in track), default=0.0)
        checks.append(Check("уезжал из холла", farthest >= LEFT_M, f"дальше всего {farthest:.2f} м"))
    for point in scene.visits:
        gap = closest(track, point)
        checks.append(Check(f"заехал в {point}", gap <= ARRIVED_M, f"ближе всего {gap:.2f} м"))
    for point in scene.never:
        gap = closest(track, point)
        checks.append(Check(f"не заезжал в {point}", gap > ARRIVED_M, f"ближе всего {gap:.2f} м"))
    if scene.stands is not None:
        gap = apart(track[-1], scene.stands) if track else math.inf
        still = bool(track) and is_still(track, track[-1].at - STILL_S, track[-1].at)
        where = f"в {gap:.2f} м, {'стоит' if still else 'едет'}"
        checks.append(Check(f"встал у {scene.stands}", gap <= scene.near_m and still, where))
    return checks


class Stand:
    """Живой стенд: сказать, прочесть журнал голоса, следить за моделью."""

    def __init__(self, sound: str, sandbox: str, gazebo: str) -> None:
        self._sound, self._sandbox, self._gazebo = sound, sandbox, gazebo
        self.track: List[Place] = []
        self._follower: Optional[subprocess.Popen] = None

    def _ssh(self, host: str, script: str, timeout_s: float) -> str:
        """Сценарий на плате. Связь оборвалась раньше первой строки ответа - сценарий не начинался, заходим ещё раз.
        Поэтому :meth:`say` первым делом печатает время: дошедшую фразу второй раз не скажем."""
        for left in reversed(range(SSH_TRIES)):
            try:
                done = subprocess.run(
                    ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", host, "bash -s"],
                    input=script.encode("utf-8"),
                    capture_output=True,
                    timeout=timeout_s,
                    check=False,
                )
            except subprocess.TimeoutExpired as late:
                broken, answer = True, late.stdout or b""
            else:
                broken, answer = done.returncode == 255, done.stdout
            if not broken:
                return answer.decode("utf-8", "replace")
            if answer or not left:
                break
            time.sleep(SSH_PAUSE_S)
        raise RuntimeError(f"{host} не отвечает по ssh")

    def follow(self) -> None:
        """Поза модели - в ``track``, раз в полсекунды, пока идёт прогон."""
        command = (
            f"docker exec {self._gazebo} bash -c 'echo $$ > {FOLLOWER_PID}; source /opt/ros/lyrical/setup.bash; "
            "exec gz topic -e --json-output -t /model/rob_box/ground_truth/odom'"
        )
        self._follower = subprocess.Popen(
            ["ssh", "-o", "BatchMode=yes", self._sandbox, command],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        )
        threading.Thread(target=self._read_track, daemon=True).start()

    def _read_track(self) -> None:
        for line in self._follower.stdout:
            now = time.time()
            if self.track and now - self.track[-1].at < 0.5:
                continue
            try:
                position = json.loads(line)["pose"].get("position", {})
            except (ValueError, KeyError):
                continue
            self.track.append(Place(now, position.get("x", 0.0), position.get("y", 0.0)))

    def close(self) -> None:
        """Оборванный ssh читателя в контейнере не гасит: он жил бы до конца стенда."""
        if self._follower is not None:
            self._ssh(self._sandbox, f"docker exec {self._gazebo} bash -c 'kill $(cat {FOLLOWER_PID})'\n", 30.0)
            self._follower.terminate()

    def owner_mode(self) -> str:
        """Режим подтверждения поездок, каким его оставил хозяин; пусто - он о нём не говорил."""
        return self._ssh(self._sound, f"docker exec voice-assistant cat {OWNER_MODE} 2>/dev/null\n", 30.0)

    def give_back(self, mode: str) -> None:
        """Вернуть режим хозяина. Узел прочтёт файл, когда ``hil.sh off`` пересоздаст контейнер голоса."""
        packed = base64.b64encode(mode.encode("utf-8")).decode("ascii")
        change = f"echo {packed} | base64 -d > {OWNER_MODE}" if mode else f"rm -f {OWNER_MODE}"
        self._ssh(self._sound, f"docker exec voice-assistant bash -c '{change}'\n", 30.0)

    def say(self, phrase: str) -> Tuple[float, float]:
        """Сказать; когда - по часам платы и по здешним."""
        packed = base64.b64encode(phrase.encode("utf-8")).decode("ascii")
        script = f"""
T="$(echo {packed} | base64 -d)"
date -u +%s.%N
docker exec -e T="$T" voice-assistant /ros_scripts/ros_tool.sh -t 15 bash -lc 'source /opt/ros/$ROS_DISTRO/setup.bash
source /ws/install/setup.bash
ros2 topic pub --once /voice/stt/utterance rob_box_dialog_msgs/msg/Utterance \\
    "{{text: \\"$T\\", source: respeaker, provider: yandex}}"' \\
    >/dev/null 2>&1 </dev/null && echo ok
"""
        answer = self._ssh(self._sound, script, 40.0).split()
        if len(answer) != 2:
            raise RuntimeError("фраза до робота не дошла: у /voice/stt/utterance нет подписчика")
        return float(answer[0]), time.time()

    def busy(self, seconds: int) -> bool:
        """Говорил ли робот или кончал тул за последние секунды - по часам платы."""
        script = f"docker logs voice-assistant --since {seconds}s 2>&1 | grep -acE '{JOURNAL_GREP}'\n"
        return self._ssh(self._sound, script, 40.0).strip() not in ("", "0")

    def events(self, since: float) -> List[Event]:
        moment = datetime.fromtimestamp(since, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")
        script = f"docker logs voice-assistant --timestamps --since {moment} 2>&1 | grep -aE '{JOURNAL_GREP}'\n"
        return [event for event in events_of(self._ssh(self._sound, script, 40.0)) if event.at >= since]


def wait_for(ready, limit_s: float) -> bool:
    """Ждать условия не дольше ``limit_s``."""
    deadline = time.time() + limit_s
    while time.time() < deadline:
        if ready():
            return True
        time.sleep(POLL_S)
    return False


def at_rest(track: Sequence[Place], point: Optional[Point], near_m: float) -> bool:
    """Робот стоит - и, если место названо, у него."""
    if not track or not is_still(track, track[-1].at - STILL_S, track[-1].at) or track[-1].at - track[0].at < STILL_S:
        return False
    return point is None or apart(track[-1], point) <= near_m


def play(stand: Stand, scene: Scene) -> List[Check]:
    """Провести сцену и рассудить её."""
    if not at_rest(stand.track, HALL, ARRIVED_M):
        stand.say("Робот, поезжай в холл")
        if not wait_for(lambda: at_rest(stand.track, HALL, ARRIVED_M), HOME_S):
            return [Check("начало сцены в холле", False, "робот в холл не вернулся")]
    wait_for(lambda: not stand.busy(QUIET_S), QUIET_LIMIT_S)
    began, checks, board_at = time.time(), [], 0.0
    for step in scene.steps:
        if isinstance(step.after, str):
            cue = re.compile(step.after)
            if not wait_for(lambda: any(cue.search(event.said) for event in stand.events(board_at)), CUE_S):
                return [*checks, Check(f"перед «{step.say}»", False, f"робот не сказал {step.after!r}")]
            time.sleep(CUE_PAUSE_S)
        else:
            time.sleep(step.after)
        board_at, here_at = stand.say(step.say)
        print(f"  → {step.say}", flush=True)

        def judged(step: Step = step, board_at: float = board_at, here_at: float = here_at) -> List[Check]:
            return judge_step(step, stand.events(board_at), stand.track, here_at)

        if step.halts or step.waits:
            time.sleep(max(STOP_WITHIN_S + STILL_S, WAITS_S))
        elif step.tool or step.said:
            wait_for(lambda: all(check.ok for check in judged()), step.within_s)
        checks += judged()
    if scene.stands is not None:
        wait_for(lambda: at_rest(stand.track, scene.stands, scene.near_m), scene.settle_s)
    return checks + judge_end(scene, [place for place in stand.track if place.at >= began])


def total(rows: Sequence[str], failed: int, broken: str) -> str:
    """Последняя строка вердикта. Оборванный прогон на успех не похож: 28.12.2026 связь пропала до первой проверки, а в
    ``verdict.txt`` стояло «Итог: FAIL — 0»."""
    passed = len(rows) - failed
    if broken or not rows:
        return f"Прогон оборван, вердикта нет: {broken or 'ни одной проверки'} (до обрыва PASS {passed}, FAIL {failed})"
    return f"Итог: FAIL — {failed}, PASS — {passed}"


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scene", action="append", choices=[scene.name for scene in SCENES], help="только эти сцены")
    parser.add_argument("--repeat", type=int, default=1, help="сколько раз каждую: модель отвечает по-разному")
    parser.add_argument("--out", type=Path, required=True, help="каталог вердикта и пути робота")
    parser.add_argument("--list", action="store_true", help="назвать сцены и выйти")
    arguments = parser.parse_args(argv)
    if arguments.list:
        print("\n".join(f"{scene.name}: {' → '.join(step.say for step in scene.steps)}" for scene in SCENES))
        return 0
    stand = Stand(
        os.environ["HIL_SOUND_HOST"], os.environ["HIL_SANDBOX_HOST"], f"{os.environ['HIL_SIM_PREFIX']}-gazebo"
    )
    arguments.out.mkdir(parents=True, exist_ok=True)
    rows: List[str] = []
    failed, broken, mode = 0, "", stand.owner_mode()
    stand.follow()
    try:
        if not wait_for(lambda: bool(stand.track), 30.0):
            raise RuntimeError("поза модели из Gazebo не идёт")
        time.sleep(STILL_S + 1.0)
        for scene in [one for one in SCENES if not arguments.scene or one.name in arguments.scene]:
            for number in range(1, arguments.repeat + 1):
                print(f"[{scene.name}] {number} из {arguments.repeat}", flush=True)
                for check in play(stand, scene):
                    failed += not check.ok
                    rows.append(
                        f"[{scene.name} {number}] {'PASS' if check.ok else 'FAIL'} {check.what} — {check.detail}"
                    )
                    print(rows[-1], flush=True)
    except (RuntimeError, subprocess.TimeoutExpired) as error:
        broken = str(error)
    finally:
        stand.give_back(mode)
        stand.close()
        (arguments.out / "track.csv").write_text(
            "t,x,y\n" + "".join(f"{place.at:.1f},{place.x:.3f},{place.y:.3f}\n" for place in stand.track),
            encoding="utf-8",
        )
        verdict = "\n".join([*rows, total(rows, failed, broken), ""])
        (arguments.out / "verdict.txt").write_text(verdict, encoding="utf-8")
    print(total(rows, failed, broken), file=sys.stderr if broken else sys.stdout)
    if broken or not rows:
        return 2
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
