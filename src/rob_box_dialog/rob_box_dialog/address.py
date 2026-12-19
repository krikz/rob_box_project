"""Адресовано ли роботу — решает код по одной таблице (ADR-0150 §4.2, §7.3 ревизия 5; решения В2, В12, В18).

:func:`decide` — единственное место этого решения: вейк по границам слов из таблицы ``knowledge`` (рискованные
вейки В18 выключены по умолчанию; искажённое STT первое слово — ``words.slipped_wake_rest``), Telegram
и оператор адресованы всегда, кроме обращения к координатору
(«Клод …» из Telegram). Голое «робот» после неуслышанной просьбы (В12) берёт все свежие фразы бэклога
(и куски того же рассказа) как текст хода (``pickup`` — от кого бы они ни были, кто сказал — метка каждой
фразы); бэклог пуст — только рефлекс «слушаю», 0 вызовов LLM. Окна
адресации без вейка нет (§17 Ж), кроме режима «наедине»: его включает и выключает сам человек («роббокс, мы
наедине» / «мы не одни», 10 минут без реплик — кончается сам; rob_box_project#5972) — в живом кадре режима фраза без
вейка, которую не взяло окно ответа, — ход (:data:`ALONE_PHRASE`). Другие фразы без вейка, которые робот берёт, —
ответ на его собственный вопрос
об имени ≤ 15 с, если она по грамматике похожа на ответ — имя, да/нет, отказ (В17(б), решение Шифу 21.10,
``speaker_adapter.answer_to_question``; DOA не условие), ответ приветствованному в окне 15 с после
приветствия при встрече (``speaker_adapter.answer_to_greeting``), «да»/«нет» в окне 15 с после вопроса
выступления «Сейчас играет …, выключить и зачитать?» (О9′) и стоп музыки, пока она играет («глуши музыку»: под
музыкой вейк теряется, М11 n511; ``knowledge.MUSIC_STOP_UNWOKEN_FORMS``) - ход только из этого стопа.

Чистый модуль: сообщения ROS читаются утиной типизацией (:func:`heard_from`).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field, replace
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple, Union

from rob_box_core.stt_hypotheses import NO_HYPOTHESES, SttHypotheses, hypotheses_from_msg
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.doa import phrase_direction
from rob_box_dialog.heard import repair
from rob_box_dialog.reply_grammar import NO, YES, classify_reply
from rob_box_dialog.session import SceneFrame
from rob_box_dialog import alone, ask_reply, stop_talk
from rob_box_dialog.speaker_adapter import (
    answer_to_greeting,
    answer_to_question,
    attributed_person,
    greeting_open,
    in_reply_window,
)
from rob_box_dialog.knowledge import (
    ADDRESS_FILLER_WORDS,
    ALONE_SCENE,
    ASK_REPLY_SCENE,
    COORDINATOR_NAMES,
    STOP_REPLY_SOURCE,
    STOP_TALK_SCENE,
    TRIP_ASK_KEEP_S,
    TRIP_ASK_SCENE,
)
from rob_box_dialog.words import (
    forward_meter_asked,
    has_wake_word,
    music_stop_unwoken,
    slipped_wake_rest,
    strip_wake_word,
    wake_addresses,
    wake_command,
)

#: Источники реплики (значения ``Utterance.SOURCE_*``; тест сверяет с ``.msg``).
SOURCE_RESPEAKER, SOURCE_TELEGRAM, SOURCE_OPERATOR = "respeaker", "telegram", "operator"
#: ``Addressed.source``: откуда текст хода.
VOICE, BACKLOG_PICKUP, BARE_WAKE, IDENTITY_ANSWER = "voice", "backlog_pickup", "bare_wake", "identity_answer"
#: Фраза без вейка в окне после приветствия при встрече.
GREETING_REPLY = "greeting_reply"
#: Голое «робот» в окне после приветствия, бэклог пуст (#4509): код говорит «Слушаю.», окно ответа открывается заново.
GREETING_WAKE = "greeting_wake"
#: Ходы без слов человека: текст хода не из фразы, у хода нет её ``utterance_id``.
WORDLESS: Tuple[str, ...] = (BARE_WAKE, GREETING_WAKE)
#: «Да»/«нет» без вейка в окне вопроса выступления о смене музыки (О9′) и предложения поехать («Поехать: санузел?»,
#: ``trip_ask``, rob_box_project#6159).
PERFORM_ANSWER = "perform_answer"
#: Стоп музыки без вейка, пока музыка играет (М11 n511, #4030: вейк под музыкой теряется): ход - только этот стоп.
MUSIC_STOP_UNWOKEN = "music_stop_unwoken"
#: Фраза без вейка в окне ответа на остановке маршрута (rob_box_project#5756 шаг 2б): робот там что-то сказал, и
#: человек отвечает ему, а не зовёт по имени.
STOP_REPLY = STOP_REPLY_SOURCE
#: Фраза без вейка в режиме «наедине» (rob_box_project#5972): человек сам сказал «роббокс, мы наедине», кадр режима жив.
ALONE_PHRASE = "alone_phrase"
#: Фраза без вейка в окне ответа на вопрос робота (rob_box_project#6125, шаг 6; ``ask_reply``): робот спросил («А как
#: зовут начальника?», «Скажи ещё раз?») и ждёт ответа - человек отвечает, а не зовёт по имени.
ASK_REPLY = "ask_reply"
#: ``NotAddressed.reason``.
NO_WAKE, COORDINATOR, EMPTY = "no_wake", "coordinator", "empty"
#: Вейк есть, но только посреди длинной фразы (rob_box_project#6124, ``words.wake_addresses``): рассказ о роботе в
#: третьем лице, не обращение — фон бэклога, как фраза без вейка; своя причина — для строки бэклога в журнале.
WAKE_MID_STORY = "wake_mid_story"
#: Оператор держит личность (``OperatorHold``, ТАРС работает): голос не слушаем и в бэклог не копим (§6.3).
HELD = "operator_hold"
#: Запас окна фразы на хвост VAD для направления (тот же, что у stt_node).
VAD_TAIL_S = 1.5

_COORDINATOR_RE = re.compile(r"^\s*(?:" + "|".join(COORDINATOR_NAMES) + r")(?![\w])", re.IGNORECASE)
_WORD = re.compile(r"[\w-]+")


@dataclass(frozen=True)
class Addressed:
    """Реплика адресована: ``text`` — текст хода; ``pickup`` — он взят из бэклога (В12), ``picked`` — подхваченные
    фразы с метками (``Backlog.label``: кто сказал, когда, откуда) по порядку."""

    text: str
    source: str
    pickup: bool = False
    picked: Tuple[Dict[str, Any], ...] = ()
    #: Адресованный ход с фразой (не подхват): ≤ 1 свежая фоновая фраза того же собеседника (ADR-0150 §7.3).
    recent: Tuple[Dict[str, Any], ...] = ()
    #: Адресованный ход с фразой: все фоновые фразы всех авторов за последние ``BACKGROUND_WINDOW_S`` (В23, 23.10).
    background: Tuple[Dict[str, Any], ...] = ()
    #: Сводка фона кодом (``backlog.voices_summary``): сколько голосов, кто узнан, сколько безымянных.
    background_summary: Mapping[str, Any] = field(default_factory=dict)
    #: Запасной разбор Tier-1 (``turn.tier1_of``): слова после вейка (``words.wake_command``), если они короче ``text``.
    #: Tier-1 разбирает сначала ``text`` целиком (команда до вейка — «Стоп, Робот, пожалуйста»), а это — только когда
    #: целое не Tier-1 или спорно: перед вейком эхо речи робота (n811 27.10: «четыре недели робот хватит читать…» —
    #: спорный стоп). Модель видит ``text`` целиком. «» — команда и есть ``text``.
    command: str = ""
    #: Починки STT по закрытой таблице (``heard.repair``): «что было» → «что стало» для строки лога хода;
    #: ``text`` и ``command`` уже починены.
    stt_fixes: Tuple[str, ...] = ()
    #: id фразы STT (``Utterance.utterance_id``, тот же хеш звука, что у SpeakerResult), из которой взят текст хода: по
    #: нему ход берёт голос ЭТОЙ фразы (ответ на «ты меня узнал?»). У подхвата бэклога и голого вейка - «»: текст
    #: хода не из этой фразы.
    utterance_id: str = ""
    #: Гипотезы распознавания фразы хода (``Heard.hypotheses``, #4017 шаг C1) — у хода из самой фразы, как
    #: ``utterance_id``; у подхвата и голого вейка — :data:`NO_HYPOTHESES`. Поведение по ним — шаг C2.
    hypotheses: SttHypotheses = NO_HYPOTHESES
    #: Исходная голосовая фраза целиком задаёт движение на метр с настоящим ведущим вейком.
    forward_meter: bool = field(default=False, compare=False)


@dataclass(frozen=True)
class NotAddressed:
    reason: str


Decision = Union[Addressed, NotAddressed]


def is_coordinator_call(text: str) -> bool:
    """Реплика начинается с обращения к координатору («Клод», «claude», не «Клодия»)."""
    return isinstance(text, str) and _COORDINATOR_RE.match(text) is not None


def is_bare(rest: str) -> bool:
    """После вейка нет слов, кроме заполнителей («робот», «робот, ну?») — фразы нет."""
    return all(w in ADDRESS_FILLER_WORDS for w in _WORD.findall((rest or "").lower()))


def _collapse_repeated_wake(rest: str, wake_words: Sequence[str]) -> str:
    """«Робот робот» (М11 n310): ``strip_wake_word`` снимает только первый вейк, а повтор вейка - тот же голый вызов,
    не фраза. Если после снятия ВСЕХ вейков остались одни заполнители - фразы нет (``""``), иначе ``rest`` как есть."""
    left = rest
    for _ in range(8):
        if not has_wake_word(left, wake_words):
            break
        left = strip_wake_word(left, wake_words)
    return "" if left != rest and is_bare(left) else rest


def _yes_no_in_window(frame: Optional[SceneFrame], text: str, t: float, wake_words: Sequence[str],
                      window_s: Optional[float] = None) -> bool:
    """Окно вопроса да/нет открыто и фраза — «да» или «нет». Окно — с конца вопроса, грейс микрофона включён
    (``in_grace``): целое «да»/«нет» эхом «Сейчас играет …, выключить и зачитать?» не бывает, а кадр
    открыт только после ``SpeechEvent finished`` вопроса. ``window_s`` — длина окна (``in_reply_window``): у ответа с
    вейком на предложение поехать она дольше (``knowledge.TRIP_ASK_KEEP_S``)."""
    if frame is None or not in_reply_window(frame.payload.get("asked_at"), t, in_grace=True, window_s=window_s):
        return False
    reply = classify_reply(text or "", asks_name=False, wake_words=wake_words)
    return reply is not None and reply.kind in (YES, NO)


def _woken_window(ask: Optional[SceneFrame]) -> Optional[float]:
    """Окно ответа С вейком («робот, да») на вопрос да/нет: на предложение поехать (кадр ``TripAsk``) -
    ``TRIP_ASK_KEEP_S``, дольше окна без вейка (стенд HIL 18.12.2026 10:43Z: «Роббокс, да.» через 2 мин стало
    подхватом и «Не понял»); на вопрос выступления - окно без вейка, как было (``None`` - ``REPLY_WINDOW_S``)."""
    return TRIP_ASK_KEEP_S if ask is not None and ask.kind == TRIP_ASK_SCENE else None


def _wakeless_reply(text: str, heard: Heard, question: Optional[SceneFrame],
                    greeting: Optional[SceneFrame], ask: Optional[SceneFrame] = None,
                    music_playing: bool = False, wake_words: Sequence[str] = (),
                    talk: Optional[SceneFrame] = None, asked: Optional[SceneFrame] = None) -> Decision:
    """Фраза без вейка: ответ на вопрос об имени (В17(б)), ответ на приветствие, «да»/«нет» на вопрос
    выступления (О9′), стоп музыки, пока она играет (М11 n511: «врубай все глуши музыку» - вейк потерян под
    музыкой; ход - только команда стопа, собранная кодом, ``words.music_stop_unwoken``), ответ на слова робота на
    остановке маршрута (``talk`` - кадр ``StopTalk``, ``stop_talk.answers``), ответ на вопрос робота (``asked`` - кадр
    ``AskReply``, ``ask_reply.answers``, rob_box_project#6125), или не адресована."""
    if text and answer_to_question(question, heard, wake_words=wake_words) is not None:
        return Addressed(text, IDENTITY_ANSWER)
    if text and answer_to_greeting(greeting, heard, wake_words=wake_words):
        return Addressed(text, GREETING_REPLY)
    if text and _yes_no_in_window(ask, text, heard.t, wake_words):
        return Addressed(text, PERFORM_ANSWER)
    stop = music_stop_unwoken(text) if music_playing else None
    if stop:
        return Addressed(stop, MUSIC_STOP_UNWOKEN)
    if text and stop_talk.answers(talk, heard.t):
        return Addressed(text, STOP_REPLY)
    if text and ask_reply.answers(asked, heard):
        return Addressed(text, ASK_REPLY)
    return NotAddressed(NO_WAKE)


def _held(heard: Heard, hold: Optional[SceneFrame]) -> bool:
    """Оператор держит личность, а реплика — голос с микрофона (Telegram и оператор — другие агенты)."""
    return hold is not None and heard.source not in (SOURCE_TELEGRAM, SOURCE_OPERATOR)


def decide(heard: Heard, backlog: Optional[Backlog], wake_words: Sequence[str],
           question: Optional[SceneFrame] = None, greeting: Optional[SceneFrame] = None,
           ask: Optional[SceneFrame] = None, hold: Optional[SceneFrame] = None, *,
           music_playing: bool = False, talk: Optional[SceneFrame] = None,
           alone_frame: Optional[SceneFrame] = None, asked: Optional[SceneFrame] = None) -> Decision:
    """Адресована ли реплика роботу и какой у хода текст (§4.2, В12). ``question`` — живой кадр ``Identity``
    (робот спросил имя), `greeting` — окно после приветствия, ``ask`` — окно вопроса выступления
    ``PerformAsk`` (О9′): фраза без вейка, похожая на ответ, — ход. ``hold`` — кадр ``OperatorHold``: пока он
    есть, голос с микрофона не адресован никому (Telegram и оператор — другие агенты, их кадр не касается).
    ``music_playing`` — играет ли музыка: под ней искажённый вейк пропускает и правку музыки («роботы ускорь темп»,
    ворота ``under_music`` в ``knowledge.WAKE_SLIP_GATES``). ``talk`` — кадр ``StopTalk``: робот на остановке
    маршрута сказал слова и ждёт ответа — фраза без вейка в его окне — ход (:data:`STOP_REPLY`). ``alone_frame`` —
    кадр режима «наедине» (:func:`_alone_phrase`). ``asked`` — кадр ``AskReply``: робот спросил и ждёт ответа — фраза
    без вейка в его окне — ход (:data:`ASK_REPLY`). Ход из самой фразы помнит её id (``Addressed.utterance_id``,
    :func:`_of_phrase`)."""
    decision = _decide(heard, backlog, wake_words, question, greeting, ask, hold, music_playing, talk, alone_frame,
                       asked)
    _note_answered(decision, heard, backlog)
    return _of_phrase(decision, heard, wake_words)


def _note_answered(decision: Decision, heard: Heard, backlog: Optional[Backlog]) -> None:
    """Единственная точка отметки «ход ответил человеку» (#4509): фраза с текстом (вейк, ``greeting_reply``,
    ответ на вопрос и т. п.) помечает бэклог до своего начала учтённым — фоновое до неё модель видит в снимке хода,
    голое «робот» позже не должно подхватить его второй раз. «да»/«нет» на вопрос выступления бэклог не съедает
    (#3772). Голый вейк и подхват отмечаются в ``Backlog.pickup``."""
    if (backlog is not None and isinstance(decision, Addressed) and not decision.pickup
            and decision.source not in WORDLESS + (PERFORM_ANSWER,)
            and heard.source not in (SOURCE_TELEGRAM, SOURCE_OPERATOR)):
        backlog.note_addressed(heard.t)


def _of_phrase(decision: Decision, heard: Heard, wake_words: Sequence[str]) -> Decision:
    """Ход, текст которого — сама фраза ``heard`` (не подхват бэклога и не голый вейк), — с её ``utterance_id``: по нему
    ход находит SpeakerResult этой фразы; и с её гипотезами распознавания (#4017 шаг C1)."""
    if isinstance(decision, Addressed) and not decision.pickup and decision.source not in WORDLESS:
        return replace(
            decision,
            utterance_id=heard.utterance_id,
            hypotheses=heard.hypotheses,
            forward_meter=(
                decision.source == VOICE
                and heard.source == SOURCE_RESPEAKER
                and forward_meter_asked(heard.text, wake_words)
            ),
        )
    return decision


def _decide(heard: Heard, backlog: Optional[Backlog], wake_words: Sequence[str], question: Optional[SceneFrame],
            greeting: Optional[SceneFrame], ask: Optional[SceneFrame], hold: Optional[SceneFrame],
            music_playing: bool, talk: Optional[SceneFrame] = None,
            alone_frame: Optional[SceneFrame] = None, asked: Optional[SceneFrame] = None) -> Decision:
    """Тело :func:`decide`: адресована ли реплика и какой у хода текст."""
    text = (heard.text or "").strip()
    if _held(heard, hold):
        return NotAddressed(HELD)
    if heard.source in (SOURCE_TELEGRAM, SOURCE_OPERATOR):
        if heard.source == SOURCE_TELEGRAM and is_coordinator_call(text):
            return NotAddressed(COORDINATOR)
        rest = strip_wake_word(text, wake_words)
        return Addressed(rest, heard.source) if rest else NotAddressed(EMPTY)
    woken = wake_addresses(text, wake_words)
    rest = (strip_wake_word(text, wake_words) if woken
            else slipped_wake_rest(text, wake_words, music_playing=music_playing))
    if rest is None:
        reply = _wakeless_reply(text, heard, question, greeting, ask, music_playing, wake_words, talk, asked)
        return _mid_story(_alone_phrase(reply, text, heard, backlog, alone_frame), text, wake_words)
    if woken:
        rest = _collapse_repeated_wake(rest, wake_words)
    # «Робот, да» — ответ на вопрос, не голый вейк (на «Поехать: …?» — и позже окна без вейка, :func:`_woken_window`)
    if is_bare(rest) and _yes_no_in_window(ask, rest, heard.t, wake_words, window_s=_woken_window(ask)):
        return Addressed(rest, PERFORM_ANSWER)
    return _greeting_wake(_woken(rest, heard, backlog, _command(text, rest, wake_words) if woken else ""), greeting)


def _mid_story(decision: Decision, text: str, wake_words: Sequence[str]) -> Decision:
    """Не обращение, а вейк во фразе есть — значит, он посреди длинной фразы (rob_box_project#6124): причина
    :data:`WAKE_MID_STORY` вместо «нет вейка». Окна ответа и режим «наедине» уже разобрали фразу раньше."""
    if isinstance(decision, NotAddressed) and decision.reason == NO_WAKE and has_wake_word(text, wake_words):
        return NotAddressed(WAKE_MID_STORY)
    return decision


def _alone_phrase(reply: Decision, text: str, heard: Heard, backlog: Optional[Backlog],
                  frame: Optional[SceneFrame]) -> Decision:
    """Режим «наедине» (rob_box_project#5972): фраза без вейка, которую не взяло окно ответа (имя, приветствие,
    «да»/«нет», стоп музыки, остановка маршрута — у них свой разбор, они раньше), — ход с фоном, как фраза с вейком,
    пока кадр режима жив на конец фразы (``alone.open_at``; часы сессии Личности - ``time.time``, как ``heard.t``).
    Ход - любая непустая фраза, и «да», и «ну» (как у ТАРС в шлеме), но без подхвата бэклога: тот - только по
    голому вейку."""
    if not isinstance(reply, NotAddressed) or not text or not alone.open_at(frame, heard.t):
        return reply
    return _with_background(text, heard, backlog, source=ALONE_PHRASE)


def _greeting_wake(decision: Addressed, greeting: Optional[SceneFrame]) -> Addressed:
    """Голое «робот» при пустом бэклоге в открытом окне ответа на приветствие (#4509): не пустой ход, а
    :data:`GREETING_WAKE` — человек зовёт робота ответить; рефлекс-ход молча закрывался (``pickup n=0``)."""
    if decision.source == BARE_WAKE and greeting_open(greeting):
        return replace(decision, source=GREETING_WAKE)
    return decision


def _command(text: str, rest: str, wake_words: Sequence[str]) -> str:
    """Запасной разбор Tier-1 (``Addressed.command``): слова после вейка, если перед ним было что-то ещё; иначе «»."""
    command = wake_command(text, wake_words)
    return command if command and command != rest.strip(" ,.!?;:-–—") else ""


def decide_in_session(heard: Heard, backlog: Optional[Backlog], wake_words: Sequence[str], snap: Any,
                      greeting: Optional[SceneFrame] = None) -> Decision:
    """:func:`decide` для сессии Личности: окна ответа (``Identity``, ``PerformAsk``, ``TripAsk`` — предложение поехать,
    ``StopTalk`` — разговор на остановке маршрута, ``AskReply`` — вопрос робота, #6125), удержание оператором
    (``OperatorHold``), режим «наедине» (``Alone``,
    #5972) и «музыка играет» (ворота правки музыки искажённого вейка) — из снимка; ``greeting`` — окно после приветствия
    (живёт у хоста, не в снимке).
    Единственная точка, где ROS-хост ``dialog_node`` и сухой стенд (``scripts/dialog/dry_marathon.py``)
    решают «адресована ли реплика» одинаково."""
    return decide(heard, backlog, wake_words, question=snap.top("Identity"), greeting=greeting,
                  ask=snap.top("PerformAsk") or snap.top(TRIP_ASK_SCENE), hold=snap.top("OperatorHold"),
                  music_playing=snap.music_playing,
                  talk=snap.top(STOP_TALK_SCENE), alone_frame=snap.top(ALONE_SCENE), asked=snap.top(ASK_REPLY_SCENE))


def _woken(rest: str, heard: Heard, backlog: Optional[Backlog], command: str = "") -> Addressed:
    """Вейк со словами — ход с фразой и фоновой фразой того же собеседника (§7.3); голый — подхват (В12).
    ``command`` — команда после вейка для Tier-1 (``Addressed.command``). Начало фразы и команды чинится по таблице
    известных искажений STT (``heard.repair``) — до Tier-1 и до модели."""
    if not is_bare(rest):
        return _with_background(rest, heard, backlog, command)
    taken = backlog.pickup(heard) if backlog is not None else []
    if not taken:
        return Addressed("", BARE_WAKE)
    # что не вошло в рассказ, остаётся в бэклоге и идёт в снимок с автором и возрастом: «не сходится по смыслу -
    # часть могла уйти в бэклог» модель видит данными, не правилом
    return Addressed(" ".join(e.text for e in taken), BACKLOG_PICKUP, True,
                     tuple(Backlog.label(e, heard) for e in taken),
                     background=tuple(backlog.background_since_reply(heard)),
                     background_summary=backlog.background_summary(heard))


def _with_background(rest: str, heard: Heard, backlog: Optional[Backlog], command: str = "",
                     source: str = VOICE) -> Addressed:
    """Ход с фразой ``rest``: фоновая фраза того же собеседника (§7.3), весь фон с последнего ответа (В23) и его
    сводка; начало фразы и команды Tier-1 чинится по таблице известных искажений STT (``heard.repair``)."""
    said, after_wake = repair(rest), repair(command)
    recent = backlog.recent_unaddressed(heard) if backlog is not None else None
    since = backlog.background_since_reply(heard) if backlog is not None else []
    return Addressed(said.text, source, recent=(recent,) if recent else (), background=tuple(since),
                     background_summary=backlog.background_summary(heard) if backlog is not None else {},
                     command=after_wake.text, stt_fixes=said.fixes + after_wake.fixes)


def _seconds(stamp: Any) -> float:
    return float(getattr(stamp, "sec", 0) or 0) + float(getattr(stamp, "nanosec", 0) or 0) / 1e9


def _direction(msg: Any, doa: Any, window: tuple, started: float):
    """Чтение направления фразы: трек DOA, если он есть, иначе поля ``doa_deg``/``doa_conf`` сообщения.

    NaN и отсутствие поля — не измеряли (Telegram, оператор). Порог применяет :func:`phrase_direction`.
    """
    if doa is not None and started:
        return doa.during(*window)
    angle, conf = getattr(msg, "doa_deg", None), getattr(msg, "doa_conf", None)
    if conf is None:
        return phrase_direction(None, 0.0)
    try:
        angle_f, conf_f = float(angle), float(conf)
    except (TypeError, ValueError):
        return phrase_direction(None, 0.0)
    if angle_f != angle_f or conf_f != conf_f:  # NaN
        return phrase_direction(None, 0.0)
    return phrase_direction(angle_f, conf_f)


def heard_from(msg: Any, *, now: float, doa: Any = None, person_ref: str = "", faces: Any = None) -> Heard:
    """``Utterance`` → :class:`Heard`: время — конец фразы; направление (DOA) и лица в кадре — по окну её звучания;
    гипотезы распознавания — из полей ``confidence``/``alternatives`` (нет полей — неизвестны, #4017 шаг C1).

    ``doa_deg`` фразы — применимый угол (``usable_deg``): ниже порога знания его нет, а ``doa_conf`` остаётся,
    чтобы потребитель увидел «недостоверен», а не тишину (#3784).
    """
    started, ended = _seconds(getattr(msg, "started_at", None)), _seconds(getattr(msg, "ended_at", None))
    t = ended or now
    window = (started - VAD_TAIL_S, t)
    reading = _direction(msg, doa, window, started)
    seen = faces.during(*window) if (faces is not None and started) else frozenset()
    return Heard(text=(getattr(msg, "text", "") or "").strip(), t=t, source=getattr(msg, "source", "") or "",
                 doa_deg=reading.usable_deg, doa_conf=reading.doa_conf, person_ref=person_ref or "",
                 voice_s=max(0.0, ended - started) if started else 0.0,
                 faces=seen, utterance_id=str(getattr(msg, "utterance_id", "") or ""),
                 hypotheses=hypotheses_from_msg(msg))


def person_ref_from(registry: Any, utterance_id: Optional[str]) -> str:
    """``speaker_id`` диктора этой фразы из реестра биометрии (``peek`` по id), если голос приписан профилю
    (``speaker_adapter.attributed_person``: спорный голос — никому); нет — ``""``."""
    result = registry.peek(utterance_id) if (registry is not None and utterance_id) else None
    return attributed_person(result) if isinstance(result, dict) else ""


def log_label(msg: Any) -> str:
    """Текст реплики для лога ``🎤 STT: …``: у Telegram — ``[TG:<id>] текст``.

    Формат — контракт с координатором: он читает «Клод …» из этой строки лога voice-assistant.
    """
    text = (getattr(msg, "text", "") or "").strip()
    chat_id = getattr(msg, "chat_id", 0)
    if text and chat_id and getattr(msg, "source", "") == SOURCE_TELEGRAM:
        return f"[TG:{chat_id}] {text}"
    return text
