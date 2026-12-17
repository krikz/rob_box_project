"""Отправка ответов в чат Telegram с показом процесса (ADR-0160 §2.4, #4243).

Пока идёт ход, человек видит, что робот работает, а не тишину:

1. сразу - действие «печатает» (``sendChatAction typing``; Telegram гасит его через 5 с, поэтому повтор каждые 4 с);
2. если ход длится дольше ``PROGRESS_AFTER_S`` и код хода прислал подпись шага («Думаю…», «Делаю…») - ОДИН индикатор,
   который правится, а не поток новых сообщений: сообщение с кнопкой «стоп», которое правится ``editMessageText``
   и удаляется перед ответом. В личном чате вместо него можно включить черновик ``sendMessageDraft``
   (``DRAFT_ENV``; Bot API 9.3+, временный, исчезает сам, когда уходит настоящее сообщение); отвергнут черновик -
   идёт то же сообщение;
3. ответ - сообщения :func:`chat_render.render`; если Telegram отверг разметку, та же реплика уходит голым текстом.

Кнопка «стоп» и ответ-цитата (#4243, договор с хостом диалога - :mod:`.chat_refs`):

* на индикаторе хода есть кнопка «стоп»: у правимого сообщения - инлайн-кнопка (видна в любом приложении,
  поэтому это индикатор по умолчанию и в личном чате), у черновика - родная (``can_stop``, Bot API 10.3; нажатие
  приходит обновлением ``stopped_message_generation``; рисуют её не все приложения). Нажатие снимает индикатор
  (:meth:`ChatSender.stop`); просьбу остановить ход хосту шлёт нода;
* ответ привязывается к сообщению человека цитатой (``reply_parameters``), когда без неё непонятно, на что он:
  в группе - всегда, в личном чате - только если после вопроса человек написал что-то ещё. Одна цитата на вопрос
  (:class:`ReplyQuotes`);
* конец хода (``DialogOutput kind=turn_end``) снимает индикатор, даже если ход ничего не сказал: раньше такой ход
  держал «печатает» до ``TURN_MAX_S``.

Транспорт - любой объект с методами ``python-telegram-bot`` (``send_message``, ``edit_message_text``,
``delete_message``, ``send_chat_action``, ``do_api_request``): в тестах это заглушка, часы и сон тоже подменяются.
Ход ограничен ``TURN_MAX_S``: если ответа нет, индикатор гаснет сам (честнее вечного «печатает»).
"""

from __future__ import annotations

import asyncio
import logging
import time
import os
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, Dict, List, Optional

from . import chat_refs, chat_render, observe_video, person_photo

_LOG = logging.getLogger(__name__)

#: Действие Bot API: «печатает».
ACTION_TYPING = "typing"
#: Повтор «печатает»: клиент гасит статус через 5 с.
TYPING_EVERY_S = 4.0
#: Сколько ход идёт молча, прежде чем показать подпись шага (быстрый ответ индикатора не получает).
PROGRESS_AFTER_S = 3.0
#: Как часто обновлять индикатор (счётчик секунд); правка одного сообщения чаще раза в 3 с - риск лимита Bot API.
PROGRESS_EVERY_S = 3.0
#: Новый шаг хода показываем не позже чем через столько после прошлого обновления (лимит правок Bot API).
PROGRESS_STEP_EVERY_S = 1.0
#: Потолок хода: дольше индикатор не держим.
TURN_MAX_S = 120.0
#: Шаг цикла индикатора.
TICK_S = 1.0
#: Повтор при сетевом сбое (``TimedOut``/``NetworkError``; не ``BadRequest``): всего попыток и пауза перед n-й (n * пауза).
#: Политика «дубль лучше потери»: ``TimedOut`` у ``sendMessage`` может значить «доставлено, но ответ не дошёл», и повтор
#: тогда даст второе такое же сообщение; потерянный ответ робота хуже (ответ Шифу 17:26 UTC пропал целиком).
RETRY_ATTEMPTS = 3
RETRY_PAUSE_S = 1.0
#: Идентификатор черновика: один и тот же - Telegram анимирует изменения вместо замены.
DRAFT_ID = 1

#: ``kind`` исходящего элемента очереди сверх ``DialogOutput.kind``: «ход начался» (внутренний, не с провода).
KIND_BEGIN = "begin"
#: То же: человек нажал «стоп» - снять индикатор (просьбу хосту нода шлёт сама).
KIND_STOP = "stop"
#: ``callback_data`` инлайн-кнопки «стоп» под правимым индикатором (группа или отвергнутый черновик).
STOP_CALLBACK = "chat:stop"
#: Подпись кнопки.
STOP_LABEL = "⏹ Стоп"
#: Сколько вопросов помнить как уже процитированные (на чат): одна цитата на вопрос.
QUOTED_KEPT = 64

#: Переменная окружения: по умолчанию ответы уходят «богатыми сообщениями» (Bot API 10.1 ``sendRichMessage``), при отказе - HTML.
#: Выключить: ``0`` / ``false`` / ``no`` / ``off`` (решение Шифу 03.11, #4243).
RICH_ENV = "TELEGRAM_RICH_MESSAGES"
_RICH_OFF = frozenset({"0", "false", "no", "off"})


def rich_enabled_from_env() -> bool:
    """Rich включены, если переменная не задана или не из списка «выключено»."""
    return os.environ.get(RICH_ENV, "").strip().lower() not in _RICH_OFF


#: Переменная окружения: индикатор хода в личном чате - черновиком Bot API (``sendMessageDraft``) с родной кнопкой
#: «стоп» (``can_stop``). По умолчанию выключено: приёмка #4243 07.12 - Telegram параметр принимает, а приложение
#: владельца кнопку не рисует; пока идёт черновик, на месте «Отправить» у него крутится спиннер. Поэтому индикатор
#: везде один: правимое сообщение с инлайн-кнопкой, она есть в любом приложении. Включить: ``1`` / ``true`` /
#: ``yes`` / ``on``.
DRAFT_ENV = "TELEGRAM_DRAFT_INDICATOR"
_DRAFT_ON = frozenset({"1", "true", "yes", "on"})


def draft_enabled_from_env() -> bool:
    """Черновик включён, только если переменная задана и из списка «включено»."""
    return os.environ.get(DRAFT_ENV, "").strip().lower() in _DRAFT_ON


Sleep = Callable[[float], Awaitable[Any]]


@dataclass
class _Turn:
    started: float
    #: Вопросы (ссылки на сообщения), по которым хост ещё не прислал «конец хода».
    refs: List[str] = field(default_factory=list)
    steps: List[str] = field(default_factory=list)
    changed: bool = False
    msg_id: Optional[int] = None
    shown: str = ""
    last_typing: float = -1e9
    last_progress: float = -1e9
    draft_ok: bool = True
    done: bool = False
    task: Optional["asyncio.Task[None]"] = None


def _wait_for(turn: _Turn, ref: str) -> None:
    """Ход ждёт ответа и на этот вопрос."""
    if ref and ref not in turn.refs:
        turn.refs.append(ref)


def _answered(turn: _Turn, ref: str) -> bool:
    """Хост закрыл ход по вопросу ``ref``. ``True`` - других вопросов индикатор не ждёт, его можно гасить."""
    if ref in turn.refs:
        turn.refs.remove(ref)
    return not turn.refs


class ReplyQuotes:
    """Нужна ли ответу цитата на сообщение человека (#4243).

    В группе цитата есть всегда: там пишут несколько человек. В личном чате ответ сразу под вопросом понятен и без
    неё, поэтому цитата появляется, только когда после вопроса человек написал что-то ещё (второй вопрос, «Клод …»
    координатору, фото). На один вопрос - одна цитата: остальные сообщения того же ответа идут следом без неё.
    Вывод вне хода (поздний итог действия) приходит без ссылки и цитаты не получает.
    """

    def __init__(self, last_incoming: Callable[[int], int]) -> None:
        #: Номер последнего входящего сообщения чата (его ведёт нода).
        self._last_incoming = last_incoming
        #: Вопросы, к которым цитата уже прикреплена: чат -> ссылки по порядку.
        self._quoted: Dict[int, List[str]] = {}

    def target(self, chat_id: int, ref: str) -> Optional[int]:
        """Номер сообщения, к которому прикрепить ответ, или ``None`` - цитата не нужна."""
        parsed = chat_refs.parse_ref(ref)
        if parsed is None or parsed[0] != chat_id:
            return None
        quoted = self._quoted.setdefault(chat_id, [])
        if ref in quoted:
            return None
        message_id = parsed[1]
        if _is_private(chat_id) and self._last_incoming(chat_id) <= message_id:
            return None
        quoted.append(ref)
        del quoted[:-QUOTED_KEPT]
        return message_id


def _is_private(chat_id: int) -> bool:
    """Личный чат - положительный id; у групп и каналов он отрицательный. Черновик Bot API - только для личного."""
    return chat_id > 0


def _is_transient(exc: Exception) -> bool:
    """Сетевой сбой (таймаут, обрыв связи), а не отказ Telegram по существу: повтор имеет смысл. ``telegram.error``
    не импортируем (тесты идут без библиотеки): смотрим имена в MRO - ``BadRequest`` наследует ``NetworkError`` в
    python-telegram-bot, но это отказ сервера (битая разметка, чужое сообщение), его повторять нечего."""
    names = {cls.__name__ for cls in type(exc).__mro__}
    if "BadRequest" in names:
        return False
    return bool(names & {"TimedOut", "NetworkError", "TimeoutError", "ConnectionError"})


def _is_markup_error(exc: Exception) -> bool:
    return "parse entities" in str(exc).lower() or "can't parse" in str(exc).lower()


#: Отказы Telegram, в которых дело в адресате, а не в сообщении.
_RECIPIENT_REFUSALS = ("chat not found", "bot was blocked", "bot was kicked", "user is deactivated")


def _is_recipient_error(exc: Exception) -> bool:
    """Telegram отказал из-за адресата (чата нет, бот заблокирован или выгнан): про сам вид сообщения такой
    отказ ничего не говорит. ``Forbidden`` - имя класса python-telegram-bot, как в :func:`_is_transient`."""
    names = {cls.__name__ for cls in type(exc).__mro__}
    return "Forbidden" in names or any(mark in str(exc).lower() for mark in _RECIPIENT_REFUSALS)


def _with_reply(kwargs: Dict[str, Any], reply_to: Optional[int]) -> Dict[str, Any]:
    """Аргументы отправки с ответом-цитатой (``reply_parameters`` Bot API), если она нужна. Вопрос удалён - ответ
    всё равно уходит, просто без цитаты."""
    if reply_to is not None:
        kwargs["reply_parameters"] = {"message_id": int(reply_to), "allow_sending_without_reply": True}
    return kwargs


class ChatSender:
    """Ответы и ход процесса по чатам; один ход на чат."""

    def __init__(self, bot: Any, clock: Callable[[], float] = time.monotonic, sleep: Sleep = asyncio.sleep,
                 log: logging.Logger = _LOG, rich: Optional[bool] = None,
                 last_incoming: Callable[[int], int] = lambda _chat_id: 0, draft: Optional[bool] = None) -> None:
        self.bot = bot
        #: Индикатор личного чата черновиком (иначе - правимым сообщением с кнопкой, как в группе).
        self._draft = draft_enabled_from_env() if draft is None else draft
        # Rich messages - по умолчанию вкл.: PTB 21.11.1 метода не знает, шлём сырым do_api_request; отказ - откат на HTML навсегда
        self._rich_ok = rich_enabled_from_env() if rich is None else rich
        self._clock = clock
        self._sleep = sleep
        self._log = log
        self._turns: Dict[int, _Turn] = {}
        #: Нужна ли ответу цитата на сообщение человека.
        self.quotes = ReplyQuotes(last_incoming)

    def begin(self, chat_id: int, ref: str = "") -> None:
        """Ход начался (сообщение человека ушло в диалог): «печатает» сразу, подпись шага - позже.
        ``ref`` - ссылка на это сообщение: по ней придёт «конец хода»."""
        turn = self._turns.get(chat_id)
        if turn is not None and not turn.done:
            turn.started = self._clock()  # новое сообщение подряд - срок хода считаем заново
            _wait_for(turn, ref)
            return
        turn = _Turn(started=self._clock(), draft_ok=self._draft)
        _wait_for(turn, ref)
        self._turns[chat_id] = turn
        turn.task = asyncio.ensure_future(self._pulse(chat_id, turn))

    async def turn_ended(self, chat_id: int, ref: str = "") -> None:
        """Хост сказал «ход кончился»: индикатор гаснет, если по чату не ждёт ответа другой вопрос. Ход без единой
        реплики (ответ лицом на роботе, отказ без слов) больше не держит «печатает» до потолка."""
        turn = self._turns.get(chat_id)
        if turn is not None and _answered(turn, ref):
            await self._end(chat_id)

    async def stop(self, chat_id: int) -> bool:
        """Человек нажал «стоп»: индикатор снят. ``True`` - ход шёл и было что останавливать."""
        return await self._end(chat_id)

    def set_progress(self, chat_id: int, label: str) -> None:
        if chat_id not in self._turns or self._turns[chat_id].done:
            self.begin(chat_id)
        steps = self._turns[chat_id].steps
        if not steps or steps[-1] != label:  # тот же шаг подряд - не новая строка
            steps.append(label)
            self._turns[chat_id].changed = True

    async def deliver(self, chat_id: int, text: str, role: str = "", ref: str = "") -> None:
        """Ответ в чат: индикатор хода снят, реплика оформлена. ``ref`` - на какое сообщение человека это ответ:
        первое сообщение ответа уходит цитатой, если без неё непонятно (:class:`ReplyQuotes`)."""
        await self._end(chat_id)
        items = chat_render.render(text, role)
        targets = [self.quotes.target(chat_id, ref)] + [None] * len(items)  # цитата - только у первого сообщения
        for item, reply_to in zip(items, targets):
            await self._send(chat_id, item, reply_to)

    async def send_person_photo(self, chat_id: int, payload: str, fetch: Any) -> None:
        """Снимок лица в чат (#4469, ``DialogOutput.kind=photo``): индикатор хода снят, байты берёт ``fetch`` у владельца
        лиц (в потоке: вызов блокирует). Отказ владельца - честная строка с его причиной, а не тишина."""
        await self._end(chat_id)
        parsed = person_photo.parse_payload(payload)
        op = person_photo.payload_op(payload)
        args = () if parsed is None else (parsed[0],) if op == person_photo.OP_PHOTO else (parsed[0], op)  # коллаж - с op
        ok, reason, data = (await asyncio.to_thread(fetch, *args)) if parsed else (False, "bad_id", b"")
        if not (ok and data):
            self._log.warning("снимок лица не отправлен chat=%s: %s", chat_id, reason or "пустой ответ")
            text = person_photo.REFUSALS.get(reason, person_photo.REFUSAL_DEFAULT)
            await self._retry("send_message(нет снимка)", lambda: self.bot.send_message(chat_id=chat_id, text=text))
            return
        try:
            await self._retry(
                "send_photo",
                lambda: self.bot.send_photo(chat_id=chat_id, photo=data, caption=parsed[1] or None),
            )
        except Exception as exc:  # noqa: BLE001 - отказ Bot API не «отправил»
            self._log.warning("send_photo chat=%s не ушёл: %r", chat_id, exc)
            await self._say_plain(chat_id, person_photo.failed_phrase())
            return
        await self._say_plain(chat_id, person_photo.sent_phrase(parsed[1]))

    async def send_observation_video(self, chat_id: int, payload: str, fetch: Any) -> None:
        """Ролик наблюдения в чат (#6158, ``DialogOutput.kind=video``): индикатор хода снят, байты берёт ``fetch`` у
        узла наблюдения на Vision. Ролика нет - мозаика снимком; отказ узла - честная строка с его причиной."""
        await self._end(chat_id)
        parsed = observe_video.parse_payload(payload)
        if parsed is None:
            ok, reason, kind, data = False, "bad_id", "", b""
        else:
            ok, reason, kind, data = await asyncio.to_thread(fetch, parsed[0], observe_video.OP_CLIP)
        if not (ok and data):
            self._log.warning("ролик наблюдения не отправлен chat=%s: %s", chat_id, reason or "пустой ответ")
            await self._say_plain(chat_id, observe_video.refusal(reason))
            return
        caption = parsed[1] or None
        if kind == observe_video.KIND_VIDEO:
            name, send = "send_video", lambda: self.bot.send_video(
                chat_id=chat_id, video=data, caption=caption, supports_streaming=True
            )
        else:
            name, send = "send_photo(мозаика)", lambda: self.bot.send_photo(chat_id=chat_id, photo=data, caption=caption)
        try:
            await self._retry(name, send)
        except Exception as exc:  # noqa: BLE001 - отказ Bot API не «отправил»
            self._log.warning("%s chat=%s не ушёл: %r", name, chat_id, exc)
            await self._say_plain(chat_id, observe_video.SEND_FAILED)

    async def close(self) -> None:
        for chat_id in list(self._turns):
            await self._end(chat_id)

    async def _pulse(self, chat_id: int, turn: _Turn) -> None:
        try:
            while not turn.done and self._clock() - turn.started < TURN_MAX_S:
                await self._tick(chat_id, turn)
                await self._sleep(TICK_S)
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # noqa: BLE001 - индикатор не должен ронять ответ
            self._log.warning("индикатор хода chat=%s упал: %r", chat_id, exc)
        await self._finish(chat_id, turn)

    async def _tick(self, chat_id: int, turn: _Turn) -> None:
        now = self._clock()
        if now - turn.last_typing >= TYPING_EVERY_S:
            turn.last_typing = now
            await self._typing(chat_id)
        elapsed = now - turn.started
        due = PROGRESS_STEP_EVERY_S if turn.changed else PROGRESS_EVERY_S  # новый шаг видно раньше счётчика секунд
        if turn.steps and elapsed >= PROGRESS_AFTER_S and now - turn.last_progress >= due:
            turn.last_progress, turn.changed = now, False
            await self._show_progress(chat_id, turn, chat_render.progress(turn.steps, elapsed))

    async def _say_plain(self, chat_id: int, text: str) -> None:
        """Строка кода в чат без разметки. Сбой самой строки — в лог, ход не роняем."""
        try:
            await self._retry("send_message", lambda: self.bot.send_message(chat_id=chat_id, text=text))
        except Exception as exc:  # noqa: BLE001
            self._log.warning("фраза снимка не ушла chat=%s: %r", chat_id, exc)

    async def _retry(self, what: str, call: Callable[[], Awaitable[Any]]) -> Any:
        """Вызов Bot API с повтором при сетевом сбое; отказ по существу и последняя неудача уходят наверх."""
        for attempt in range(1, RETRY_ATTEMPTS + 1):
            try:
                return await call()
            except Exception as exc:  # noqa: BLE001
                if attempt == RETRY_ATTEMPTS or not _is_transient(exc):
                    raise
                self._log.warning("%s: сеть (%s), повтор %s из %s", what, type(exc).__name__, attempt + 1,
                                  RETRY_ATTEMPTS)
                await self._sleep(RETRY_PAUSE_S * attempt)

    async def _typing(self, chat_id: int) -> None:
        try:
            await self.bot.send_chat_action(chat_id=chat_id, action=ACTION_TYPING)
        except Exception as exc:  # noqa: BLE001
            self._log.debug("send_chat_action chat=%s: %r", chat_id, exc)

    async def _show_progress(self, chat_id: int, turn: _Turn, item: chat_render.Rendered) -> None:
        if _is_private(chat_id) and turn.draft_ok and turn.msg_id is None:
            # can_stop (Bot API 10.3): у черновика появляется кнопка «стоп»; нажатие приходит обновлением
            # stopped_message_generation. Черновик после нажатия не держим: ход остановлен, показывать нечего.
            kwargs = {"chat_id": chat_id, "draft_id": DRAFT_ID, "text": item.text, "parse_mode": item.parse_mode,
                      "can_stop": True}
            try:
                await self._retry("sendMessageDraft",
                                  lambda: self.bot.do_api_request("sendMessageDraft", api_kwargs=kwargs))
                return
            except Exception as exc:  # noqa: BLE001 - черновик недоступен: один правимый индикатор сообщением
                if _is_transient(exc):  # сеть моргнула: этот шаг пропущен, на следующем тике попробуем снова
                    return
                turn.draft_ok = False
                self._log.info("sendMessageDraft chat=%s отвергнут (%r): индикатор - правимое сообщение", chat_id, exc)
        await self._edit_progress_message(chat_id, turn, item)

    async def _edit_progress_message(self, chat_id: int, turn: _Turn, item: chat_render.Rendered) -> None:
        if item.text == turn.shown:
            return
        turn.shown = item.text
        # Инлайн-кнопка «стоп»: у сообщения-индикатора родной кнопки черновика нет. Правка текста без
        # reply_markup кнопку убрала бы, поэтому она передаётся и при каждой правке.
        markup = {"inline_keyboard": [[{"text": STOP_LABEL, "callback_data": STOP_CALLBACK}]]}
        if turn.msg_id is None:
            sent = await self._retry("send_message(индикатор)", lambda: self.bot.send_message(
                chat_id=chat_id, text=item.text, parse_mode=item.parse_mode, disable_notification=True,
                reply_markup=markup))
            turn.msg_id = int(sent.message_id)
        else:
            msg_id = turn.msg_id
            await self._retry("edit_message_text", lambda: self.bot.edit_message_text(
                chat_id=chat_id, message_id=msg_id, text=item.text, parse_mode=item.parse_mode,
                reply_markup=markup))

    async def _end(self, chat_id: int) -> bool:
        """Снять индикатор хода. ``True`` - ход шёл; ``False`` - снимать было нечего."""
        turn = self._turns.get(chat_id)
        if turn is None or turn.done:
            return False
        turn.done = True
        task = turn.task
        if task is not None and task is not asyncio.current_task():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await self._finish(chat_id, turn)
        return True

    async def _finish(self, chat_id: int, turn: _Turn) -> None:
        turn.done = True
        if self._turns.get(chat_id) is turn:
            del self._turns[chat_id]
        if turn.msg_id is not None:
            msg_id, turn.msg_id = turn.msg_id, None
            try:
                await self._retry("delete_message", lambda: self.bot.delete_message(chat_id=chat_id, message_id=msg_id))
            except Exception as exc:  # noqa: BLE001
                self._log.debug("delete_message chat=%s: %r", chat_id, exc)

    async def _send_rich(self, chat_id: int, item: chat_render.Rendered, reply_to: Optional[int] = None) -> bool:
        """Реплика богатым сообщением (``rich_message.html`` - тот же HTML, что у :func:`chat_render.render`); ``False`` -
        Telegram отказал, дальше идёт обычный HTML. Отказ по существу выключает rich до перезапуска; отказ по
        адресату (:func:`_is_recipient_error`) - нет."""
        kwargs = _with_reply({"chat_id": chat_id, "rich_message": {"html": item.text}}, reply_to)
        try:
            await self._retry("sendRichMessage", lambda: self.bot.do_api_request("sendRichMessage", api_kwargs=kwargs))
            return True
        except Exception as exc:  # noqa: BLE001
            if _is_recipient_error(exc):
                # Отказ по адресату: одному чату не дошло - остальным rich не выключаем (приёмка #4243, 07.12:
                # один ответ в несуществующий чат выключил rich всем до перезапуска бота).
                self._log.warning("sendRichMessage chat=%s: отказ по адресату (%r), rich остаётся", chat_id, exc)
                return False
            self._rich_ok = _is_transient(exc)  # сеть моргнула - rich остаётся; отказ сервера - выключаем
            self._log.warning("sendRichMessage отвергнут (%r): ответы идут обычным HTML, chat=%s", exc, chat_id)
            return False

    async def _send(self, chat_id: int, item: chat_render.Rendered, reply_to: Optional[int] = None) -> None:
        if self._rich_ok and await self._send_rich(chat_id, item, reply_to):
            return
        # у робота ссылка - не карточка сайта
        options = _with_reply({"link_preview_options": {"is_disabled": True}}, reply_to)
        try:
            await self._retry("send_message", lambda: self.bot.send_message(
                chat_id=chat_id, text=item.text, parse_mode=item.parse_mode, **options))
        except Exception as exc:  # noqa: BLE001
            if not _is_markup_error(exc):
                raise
            self._log.warning("разметка отвергнута (%r): реплика уходит голым текстом, chat=%s", exc, chat_id)
            await self._retry("send_message(plain)", lambda: self.bot.send_message(
                chat_id=chat_id, text=item.plain, **options))


__all__ = [
    "ACTION_TYPING", "ChatSender", "DRAFT_ENV", "DRAFT_ID", "KIND_BEGIN", "KIND_STOP", "PROGRESS_AFTER_S", "RETRY_ATTEMPTS",
    "RICH_ENV", "STOP_CALLBACK", "STOP_LABEL", "TURN_MAX_S",
]
