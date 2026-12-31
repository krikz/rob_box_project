"""Чистое выключение робота: платы гаснут по просьбе, а не от пропажи питания (#5396).

Зачем. Внезапное отключение портит карты памяти, а робот гас именно так: кнопкой питания или сам, когда садилась
батарея.

Кто просит. Человек словами «робот, выключайся» (тул ``power_off``) и батарея на исходе (``battery_state_node``). Оба
говорят с агентом здоровья своей платы (``container_agent.py``)::

    POST /power_off {"reason": "попросил человек", "after_s": 12}   # только со своей платы, 127.0.0.1
      200 {"off": ["main", "sound", "vision"], "silent": [], "after_s": 12.0, "cut": false}
      409 {"refuse": "hil"}

Агент спрашивает соседей, можно ли их гасить (``GET /power_off``), и передаёт им просьбу (``POST /power_off_board``):
её плата принимает только от другой платы робота, иначе погасить его мог бы любой в этой сети.
``silent`` - платы, которые не ответили: они останутся включёнными. Хоть одна против - не гаснет ни одна. Причина
отказа пока одна, ``hil``: стоит замок стенда, рядом с роботом никого, а включить его можно только кнопкой.

Кто гасит. Не агент: через ``after_s`` секунд он пишет файл-просьбу, а на хосте его ждёт юнит
``robbox-power-off.path`` (``host/common/power/``) и вызывает ``systemctl poweroff``. Плата с голосом гаснет последней,
чтобы робот договорил.

Кто снимает питание. Плата питания, по сигналу платы датчиков; просит об этом агент той платы, у которой есть мост к
ней (``HEALTH_AGENT_POWER_CUT_URL``, Sound Pi). Просит заранее, с запасом на выключение, и только если гаснут все:
молчащая плата может в это время писать на карту. ``cut`` - питание снимут; ``false`` - платы питания нет или она не
ответила, погасший робот ждёт кнопки.

Где файл-просьба не задан (площадка на katana), выключать нечего: эти адреса отвечают 404.

Только стандартная библиотека, как у самого агента.
"""

from __future__ import annotations

import http.client
import json
import os
import threading
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

#: Платы робота по проводу: гаснут вместе. Переопределяется ``HEALTH_AGENT_BOARDS`` (``плата=url,плата=url``).
DEFAULT_BOARDS = "main=http://10.1.1.10:9108,vision=http://10.1.1.11:9108,sound=http://10.1.1.12:9108"
#: Через сколько секунд гаснуть, если в просьбе не сказано: хватает, чтобы договорить прощание.
DEFAULT_AFTER_S = 12.0
MAX_AFTER_S = 60.0
#: Плата с голосом: гаснет позже остальных на ``VOICE_EXTRA_S``.
VOICE_BOARD = "sound"
VOICE_EXTRA_S = 4.0
#: За столько хост забирает файл-просьбу. Не забрал - юнита на плате нет.
PICKUP_S = 10.0
#: Срок ответа соседней платы: провод внутри робота, отвечает она за миллисекунды. Больше нельзя: диалог ждёт тул
#: три секунды, а потом говорит «не знаю, вышло ли».
PEER_TIMEOUT_S = 1.5
#: Через столько после срока своей платы снимать питание. Платы гаснут за 5-13 с.
CUT_AFTER_S = 60.0
#: Срок ответа моста платы датчиков: он на этой же плате и сам ждёт её полсекунды.
CUT_TIMEOUT_S = 0.8
#: Сколько знаков причины уходит в журналы плат и сколько байт просьбы агент вообще читает.
REASON_MAX = 200
BODY_MAX = 4096
#: Просьба ко всему роботу и к одной плате (её шлёт соседний агент).
ROBOT_PATH = "/power_off"
BOARD_PATH = "/power_off_board"
PATHS = (ROBOT_PATH, BOARD_PATH)
#: Своя плата: сеть у контейнеров робота - хоста.
OWN_ADDRESS = "127.0.0.1"
#: Замок стенда HIL: идёт проверка, рядом с роботом никого.
REFUSE_HIL = "hil"

Reply = Tuple[int, Dict[str, Any]]


def call_json(url: str, ask: Optional[Mapping[str, Any]] = None, timeout: float = PEER_TIMEOUT_S) -> Optional[Dict]:
    """Ответ соседнего агента: ``GET`` или ``POST`` с ``ask``. Не ответил, отказал, ответил не JSON - ``None``."""
    body = None if ask is None else json.dumps(ask).encode("utf-8")
    try:
        with urllib.request.urlopen(urllib.request.Request(url, data=body), timeout=timeout) as response:
            answer = json.loads(response.read().decode("utf-8"))
    except (OSError, ValueError, http.client.HTTPException):
        return None
    return answer if isinstance(answer, dict) else None


def start_timer(seconds: float, action: Callable[[], None]) -> None:
    """Вызвать ``action`` через ``seconds`` секунд, не держа ответ."""
    timer = threading.Timer(seconds, action)
    timer.daemon = True
    timer.start()


def log_line(line: str) -> None:
    print(f"выключение: {line}", flush=True)


class PowerOff:
    """Просьбы о выключении, которые пришли агенту этой платы."""

    def __init__(
        self,
        host: str,
        request_file: str,
        boards: Mapping[str, str],
        hil_lock: str = "",
        cut_url: str = "",
        call: Callable[..., Optional[Dict]] = call_json,
        later: Callable[[float, Callable[[], None]], None] = start_timer,
        log: Callable[[str], None] = log_line,
    ) -> None:
        self._host = host
        self._file = request_file
        self._others = {name: url for name, url in boards.items() if name != host}
        self._known = {OWN_ADDRESS, *(urllib.parse.urlsplit(url).hostname for url in boards.values())}
        self._hil_lock = hil_lock
        self._cut_url = cut_url
        self._call = call
        self._later = later
        self._log = log
        self._guard = threading.Lock()
        self._going = False
        self._cut = False

    def get(self) -> Reply:
        """Можно ли гасить эту плату: пустое ``refuse`` - можно."""
        return 200, {"host": self._host, "refuse": self._refusal()}

    def post(self, path: str, body: bytes, client: str) -> Reply:
        """Просьба ``path`` с телом ``body`` от адреса ``client``."""
        try:
            ask = json.loads(body.decode("utf-8") or "{}")
            reason = " ".join(str(ask.get("reason") or "без причины").split())[:REASON_MAX]
            seconds = min(max(float(ask.get("after_s", DEFAULT_AFTER_S)), 0.0), MAX_AFTER_S)
            cut = bool(ask.get("cut"))
        except (AttributeError, TypeError, ValueError):
            return 400, {"error": "нужен JSON: reason, after_s"}
        if client not in (self._known if path == BOARD_PATH else {OWN_ADDRESS}):
            self._log(f"просьба с чужого адреса {client} отклонена: {reason}")
            return 403, {"error": "робота гасят только его платы"}
        return self._board(reason, seconds, cut) if path == BOARD_PATH else self._robot(reason, seconds)

    def _refusal(self) -> str:
        return REFUSE_HIL if self._hil_lock and os.path.exists(self._hil_lock) else ""

    def _robot(self, reason: str, seconds: float) -> Reply:
        """Погасить все платы: сначала спросить соседей, потом передать просьбу тем, кто ответил."""
        answers = self._ask_others()
        refusals = [self._refusal(), *(str(answer.get("refuse") or "") for answer in answers.values() if answer)]
        refusal = next((why for why in refusals if why), "")
        if refusal:
            self._log(f"отказ ({refusal}), робот остаётся включённым; просьба: {reason}")
            return 409, {"refuse": refusal}
        off, silent, cut = [self._host], [], False
        # Плата с голосом последней: питание снимают через неё, а можно ли - видно, когда ответили остальные.
        for name in sorted(answers, key=VOICE_BOARD.__eq__):
            ask = {"reason": reason, "after_s": self._term(name, seconds), "cut": not silent}
            told = None if answers[name] is None else self._call(f"{self._others[name]}{BOARD_PATH}", ask)
            (silent if told is None else off).append(name)
            cut = cut or bool(told and told.get("cut"))
        if silent:
            self._log(f"не ответили {', '.join(silent)}: останутся включёнными")
        _, own = self._board(reason, self._term(self._host, seconds), cut=not silent)
        cut = cut or bool(own.get("cut"))
        return 200, {"off": sorted(off), "silent": sorted(silent), "after_s": seconds, "cut": cut}

    def _ask_others(self) -> Dict[str, Optional[Dict]]:
        """Ответы соседей на «можно гасить?»; спрашивает разом: молчащая плата держит ответ ``PEER_TIMEOUT_S``."""
        urls = [f"{url}{ROBOT_PATH}" for url in self._others.values()]
        with ThreadPoolExecutor(max_workers=max(len(urls), 1)) as pool:
            return dict(zip(self._others, pool.map(self._call, urls)))

    @staticmethod
    def _term(name: str, seconds: float) -> float:
        return seconds + VOICE_EXTRA_S if name == VOICE_BOARD else seconds

    def _board(self, reason: str, seconds: float, cut: bool) -> Reply:
        """Погасить эту плату через ``seconds``; ``cut`` - гаснут все, питание можно снять.

        Вторая просьба подряд ничего не меняет.
        """
        refusal = self._refusal()
        if refusal:
            return 409, {"refuse": refusal}
        with self._guard:
            repeated, self._going = self._going, True
        if not repeated:
            self._log(f"плата гаснет через {seconds:g} с: {reason}")
            self._cut = cut and self._ask_cut(seconds + CUT_AFTER_S)  # до таймера: отмена не обгонит просьбу
            self._later(seconds, lambda: self._ask_host(reason))
        return 200, {"host": self._host, "after_s": seconds, "cut": self._cut}

    def _ask_cut(self, seconds: float) -> bool:
        """Попросить плату датчиков снять питание со всего робота через ``seconds``: снимет ли."""
        if not self._cut_url:
            return False
        answer = self._call(self._cut_url, {"after_s": seconds}, CUT_TIMEOUT_S) or {"why": "мост не отвечает"}
        cut = bool(answer.get("cut"))
        self._log(f"питание снимут через {seconds:g} с" if cut else f"питание снимет кнопка: {answer.get('why')}")
        return cut

    def _stay_on(self, why: str) -> None:
        """Плата не гаснет: сказать об этом и не дать снять с неё питание."""
        self._log(f"{why}, плата остаётся включённой")
        if self._cut_url:
            self._call(self._cut_url, {"after_s": 0}, CUT_TIMEOUT_S)
        self._going = self._cut = False

    def _ask_host(self, reason: str) -> None:
        """Записать файл-просьбу целиком (``os.replace``): хост просыпается на его появление."""
        try:
            with open(f"{self._file}.part", "w", encoding="utf-8") as handle:
                handle.write(f"{reason}\n")
            os.replace(f"{self._file}.part", self._file)
        except OSError as exc:
            self._stay_on(f"просьба хосту не записана ({exc})")
            return
        self._later(PICKUP_S, self._check_pickup)

    def _check_pickup(self) -> None:
        """Хост файл не забрал - убрать: иначе плата погаснет, когда юнит однажды запустят."""
        if os.path.exists(self._file):
            os.unlink(self._file)
            self._stay_on("хост просьбу не забрал (нет юнита robbox-power-off.path)")
        self._going = False


def from_env(host: str, hil_lock: str, env: Mapping[str, str]) -> Optional[PowerOff]:
    """Выключатель по настройкам агента; файл-просьба не задан - ``None``."""
    request_file = env.get("HEALTH_AGENT_POWER_FILE", "")
    if not request_file:
        return None
    pairs = (item.partition("=") for item in (env.get("HEALTH_AGENT_BOARDS") or DEFAULT_BOARDS).split(","))
    boards = {name.strip(): url.strip() for name, _, url in pairs if url}
    return PowerOff(host, request_file, boards, hil_lock, env.get("HEALTH_AGENT_POWER_CUT_URL", ""))
