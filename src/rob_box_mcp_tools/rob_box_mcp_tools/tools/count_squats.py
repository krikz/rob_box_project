#!/usr/bin/env python3
"""count_squats.py - тул ``count_squats``: «посчитай приседания» (#7602).

Отвечает сразу, а считает сам, в своём потоке: ждёт, пока человек встанет перед камерой, считает вслух, подсказывает и кончает, когда
человек отдыхает, ушёл или досчитали до заказанного. «Хватит» - тоже конец: диалог по этому слову снимает речь, и тул это слышит.

Позу считает ``pose_node`` на Vision Pi, и только пока её слушают: подписка живёт один подход. Правила и слова - у программы ``watch``
из krikz/sensorio, той же, что в приложении; в образ её кладёт ``docker/sound/voice_assistant/Dockerfile``.
"""

from __future__ import annotations

import json
import queue
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from rob_box_core import speech_client
from rob_box_nav_common import people_pose

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import squats

WATCH = ("/opt/sensorio/watch",)
#: С такой причиной диалог снимает речь по ясному стопу: «хватит», «стоп», «стой».
STOP_REASON = "tier1 "
#: Кадров с позой нет столько - зрение встало, с.
SILENT_S = 8.0
#: Дольше подход не длится, с.
LONGEST_S = 900.0

#: Почему не начал - ``reason`` данных.
POSE_OFF, NO_WATCH, BUSY = "pose_off", "no_watch", "busy"
REFUSED = {
    POSE_OFF: "Приседания пока не посчитаю: позу людей я сейчас не разбираю.",
    NO_WATCH: "Приседания пока не посчитаю: тренер не установлен.",
    BUSY: "Я уже считаю.",
}
BLIND = "Зрение замолчало, дальше не посчитаю."


class Coach:
    """Программа ``watch``: кадры - строками внутрь, что случилось - строками JSON наружу."""

    def __init__(self, program: Sequence[str], on_event: Callable[[Dict[str, Any]], None]) -> None:
        self._run: Dict[str, Any] = {}
        self._process = subprocess.Popen(
            list(program), stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf-8", bufsize=1
        )
        self._reader = threading.Thread(target=self._read, args=(on_event,), name="squats-watch", daemon=True)
        self._reader.start()

    def _read(self, on_event: Callable[[Dict[str, Any]], None]) -> None:
        for line in self._process.stdout:
            event = json.loads(line)
            if event.get("is") == "run":
                self._run = event
            else:
                on_event(event)

    def see(self, now: float, leans: Optional[squats.Leans]) -> None:
        self._process.stdin.write(squats.row(now, leans) + "\n")

    def finish(self) -> Dict[str, Any]:
        """Кадры кончились: итог подхода."""
        self._process.stdin.close()
        self._reader.join(timeout=3.0)
        return self._run

    def close(self) -> None:
        self._process.kill()
        self._process.wait(timeout=3.0)


class CountSquatsTool(MCPTool):
    """Посчитать вслух приседания человека перед камерой и подсказать, что поправить."""

    event_source = "inproc:count_squats"

    def __init__(self, node: Any, say: Callable[[str], Any], program: Sequence[str] = WATCH) -> None:
        """``say`` - сказать вслух и узнать, договорено ли (``set_intro.Spoken``)."""
        super().__init__(node)
        self._say = say
        self._program = program
        self._busy = threading.Lock()
        #: Сказанное после прошлого счёта: новый счёт важнее того, что ещё не прозвучало.
        self._last_words: List[Any] = []

    @property
    def name(self) -> str:
        return "count_squats"

    @property
    def description(self) -> str:
        return (
            "Посчитать вслух приседания человека, который стоит перед камерой, и подсказать, что поправить. Звать на «посчитай "
            "приседания», «давай приседать», «потренируй меня», «сколько раз я присяду». Отвечает сразу, считает сам и сам кончит, "
            "когда человек перестанет. goal - сколько раз человек собрался присесть, если сказал. Других упражнений не знает."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="goal",
                type="integer",
                description="До скольких считать; не сказали - 0.",
                required=False,
                default=0,
                minimum=0,
                maximum=200,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    def execute(self, goal: int = 0) -> MCPToolResult:
        if self.node.count_publishers(people_pose.TOPIC) == 0:
            return _refused(POSE_OFF)
        if not Path(self._program[0]).exists():
            return _refused(NO_WATCH)
        if not self._busy.acquire(blocking=False):
            return _refused(BUSY)
        goal = max(0, int(goal or 0))
        threading.Thread(target=self._train, args=(goal,), name="squats", daemon=True).start()
        words = squats.start_words(goal)
        return MCPToolResult(success=True, message=words, data={"goal": goal, "summary": words})

    def _train(self, goal: int) -> None:
        """Подход от начала до итога."""
        inbox: "queue.Queue[Tuple[str, Any]]" = queue.Queue()
        coach, ears = None, []
        try:
            coach = Coach(self._program, lambda event: inbox.put(("event", event)))
            session = squats.Session(coach.see, goal)
            ears = self._listen(inbox)
            blind = self._follow(session, inbox)
            words = session.summary(coach.finish())
            self.log_info(f"🏋 подход кончен: {words}")
            self._tell([BLIND] if blind and not session.count else [words])
        except Exception as error:  # noqa: BLE001 - свой поток: ошибку никто, кроме журнала, не увидит
            self.log_error(f"🏋 подход оборвался: {type(error).__name__}: {error}")
        finally:
            for ear in ears:
                self.node.destroy_subscription(ear)
            if coach is not None:
                coach.close()
            self._last_words = []
            self._busy.release()

    def _listen(self, inbox: "queue.Queue[Tuple[str, Any]]") -> List[Any]:
        """Поза и стоп - на время подхода."""
        from rob_box_dialog_msgs.msg import SpeechCancel  # noqa: PLC0415 - ROS-типы только в рантайме ноды
        from std_msgs.msg import String  # noqa: PLC0415

        def on_cancel(message: Any) -> None:
            if str(message.reason).startswith(STOP_REASON):
                inbox.put(("stop", message.reason))

        return [
            self.node.create_subscription(
                String, people_pose.TOPIC, lambda message: inbox.put(("frame", message.data)), 5
            ),
            self.node.create_subscription(SpeechCancel, speech_client.SPEECH_CANCEL_TOPIC, on_cancel, 10),
        ]

    def _follow(self, session: squats.Session, inbox: "queue.Queue[Tuple[str, Any]]") -> bool:
        """Считать до конца подхода. Вернёт, не ослеп ли робот."""
        began = seen_at = time.monotonic()
        while not session.done and time.monotonic() - began < LONGEST_S:
            try:
                kind, body = inbox.get(timeout=1.0)
            except queue.Empty:
                kind, body = "", None
            if kind == "stop":
                self.log_info(f"🏋 остановили: {body}")
                break
            if kind == "event":
                self._told(session, body)
                continue
            frame = people_pose.parse(body) if kind == "frame" else None
            if frame is not None:
                seen_at = time.monotonic()
                self._tell(session.see(frame))
            elif time.monotonic() - seen_at > SILENT_S:
                self.log_warning(f"🏋 кадров с позой нет {SILENT_S:.0f} с")
                return True
        return False

    def _told(self, session: squats.Session, event: Dict[str, Any]) -> None:
        """Приседание - счёт вслух, и то, что не успело прозвучать, уже не нужно."""
        if event.get("is") == "rep":
            marks = event.get("marks") or {}
            self.log_info(f"🏋 {event.get('count')}: бедро {marks.get('thigh')}°, спина {marks.get('back')}°")
            for spoken in self._last_words:
                if spoken is not None and spoken.talking():
                    spoken.hush()
            self._last_words = []
        self._tell(session.told(event))

    def _tell(self, phrases: List[str]) -> None:
        self._last_words.extend(self._say(phrase) for phrase in phrases if phrase)


def _refused(reason: str) -> MCPToolResult:
    words = REFUSED[reason]
    return MCPToolResult(success=False, error=reason, message=words, data={"reason": reason, "summary": words})
