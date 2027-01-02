"""Просьба снять питание со всего робота: приходит по HTTP, исполняет её плата датчиков (#5396).

Когда роботу говорят «выключайся», его компьютеры гаснут сами, а питание после них снимает плата питания - по сигналу
платы датчиков (прошивка с 3.4). Просит агент здоровья Sound Pi (``docker/common/scripts/health/board_power.py``), если
гаснут все три компьютера::

    POST /power_cut {"after_s": 76}   # через сколько секунд снять, до 255; 0 - передумали
      200 {"cut": true}
      200 {"cut": false, "why": "no_power_board"}

Адрес только свой, 127.0.0.1, порт задаёт ``POWER_CUT_PORT``. С платой датчиков говорит один поток узла: поток HTTP
кладёт просьбу и ждёт, что плата ответит.
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import queue
import threading
from typing import Any, Dict, Optional

from rob_box_perception.sensor_hub import messages as hub
from rob_box_perception.sensor_hub.session import HubSession

ADDRESS = '127.0.0.1'
PATH = '/power_cut'
MAX_SECONDS = 255
BODY_MAX = 1024
#: Срок ответа платы: узел говорит с ней десять раз в секунду, сама она отвечает за миллисекунды.
ANSWER_TIMEOUT_S = 0.5
#: Почему питание не снимут: платы датчиков нет; она есть, но молчит; она отказала - по коду отказа.
NO_HUB = 'no_hub'
HUB_SILENT = 'hub_silent'
REFUSALS = {
    hub.AckStatus.UNKNOWN_COMMAND: 'old_firmware',
    hub.AckStatus.UNAVAILABLE: 'no_power_board',
}


def _empty(box: queue.Queue) -> None:
    while True:
        try:
            box.get_nowait()
        except queue.Empty:
            return


class PowerCut:
    """Просьба и ответ на неё: ``ask`` зовёт поток HTTP, остальное - поток узла."""

    def __init__(self) -> None:
        """Начать без просьб."""
        self._one_at_a_time = threading.Lock()
        self._asked: queue.Queue = queue.Queue()
        self._answers: queue.Queue = queue.Queue()
        self._seconds = 0
        self.server: Optional[ThreadingHTTPServer] = None

    def listen(self, port: str, logger: Any) -> None:
        """Принимать просьбы на ``127.0.0.1:port`` в своём потоке; порт не назван - не принимать."""
        if not port:
            return
        try:
            self.server = ThreadingHTTPServer((ADDRESS, int(port)), _handler(self))
        except (OSError, OverflowError, ValueError) as exc:
            logger.error(f'the robot cannot cut its own power: POWER_CUT_PORT={port}: {exc}')
            return
        threading.Thread(target=self.server.serve_forever, name='power-cut', daemon=True).start()

    def close(self) -> None:
        """Больше не принимать."""
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()

    def ask(self, seconds: int, timeout: float = ANSWER_TIMEOUT_S) -> Dict[str, Any]:
        """Попросить плату и дождаться её ответа; ``seconds`` 0 - отменить прежнюю просьбу."""
        with self._one_at_a_time:
            _empty(self._answers)   # ответ, который опоздал к прошлой просьбе
            self._asked.put(seconds)
            try:
                return self._answers.get(timeout=timeout)
            except queue.Empty:
                _empty(self._asked)
                return {'cut': False, 'why': HUB_SILENT}

    def pass_on(self, session: Optional[HubSession]) -> None:
        """Отдать просьбу плате датчиков; ``session`` ``None`` - порт закрыт, платы нет."""
        try:
            seconds = self._asked.get_nowait()
        except queue.Empty:
            return
        if session is None or not session.compatible:
            self._answers.put({'cut': False, 'why': NO_HUB})
            return
        self._seconds = seconds
        session.request(hub.cmd_power_off(seconds) if seconds else hub.cmd_cancel_power_off())

    def answered(self, ack: hub.Ack) -> None:
        """Плата ответила на просьбу."""
        if ack.ok:
            self._answers.put({'cut': self._seconds > 0})
        else:
            self._answers.put({'cut': False, 'why': REFUSALS.get(ack.status, f'status_{ack.status}')})


def _seconds_in(body: bytes) -> Optional[int]:
    """Срок из тела просьбы, целые секунды с запасом вверх; ``None`` - просьба негодная."""
    try:
        seconds = math.ceil(json.loads(body.decode('utf-8'))['after_s'])
    except (KeyError, OverflowError, TypeError, ValueError):
        return None
    return seconds if 0 <= seconds <= MAX_SECONDS else None


def _handler(power_cut: PowerCut) -> type:
    class Handler(BaseHTTPRequestHandler):

        def do_POST(self) -> None:  # noqa: N802 - имя задаёт http.server
            length = min(int(self.headers.get('Content-Length') or 0), BODY_MAX)
            seconds = _seconds_in(self.rfile.read(length))
            if self.path != PATH:
                self._send(404, {'error': 'not found'})
            elif seconds is None:
                self._send(400, {'error': f'нужен JSON: after_s от 0 до {MAX_SECONDS}'})
            else:
                self._send(200, power_cut.ask(seconds))

        def _send(self, status: int, answer: Dict[str, Any]) -> None:
            body = json.dumps(answer, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args: Any) -> None:
            """Не писать каждый запрос в журнал: о просьбе скажет сама плата."""

    return Handler
