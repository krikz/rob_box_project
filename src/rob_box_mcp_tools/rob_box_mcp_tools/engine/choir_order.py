"""«Спой хором …» (#5542): мелодия из библиотеки робота голосами Химеры или новая песня со словами.

Слово Шифу 23.12: «спой хором инспектор гаджет, он почему-то не берет мелодию инспектор гаджета, хотя она у него точно
есть» — на «спой» робот сочинял стишок под случайный бит. Теперь название ищет тот же поиск, что у «сыграй …», поют
найденные ноты. Готовый хор играет сразу; нового ждать минуту-другую — всё это время ту же мелодию держит синт
(``BridgeHold``), хор входит на такте. Не нашлось — честный отказ, а не похожая мелодия: минуту раскладывать не то, что
просили, незачем.

Просят сочинить («придумай песню про … и спой хором») или вместо названия — рассказ, о чём петь: слова пишет модель
(:mod:`.gen.choir_words`), мелодию, гармонию и форму — код (``rob_box_music.arrange.new_song``); «… под доктор дре» —
слова ложатся на ноты этой песни. «Хором спой эту песню» после рэпа — хор поёт сам рэп (``recited``,
``rob_box_music.arrange.given_words``). Что просят, разбирает :mod:`.choir_request`: там же срок («на пять минут») и
просьба прислать файл в чат. Готовое и названия выбирает :mod:`.choir_pick`, ноты по названию ищет
:mod:`.choir_find`, фразы — в :mod:`.choir_say`.

Пока песня готовится, «стоп» её отменяет (:mod:`.coming_order`): сама она уже не запоёт, а допетое ляжет на полку.

«Спой калинку аллигатором» — солирует зверь Химеры, хор подпевает (:mod:`.gen.beasts`); в обычную песню он заходит
гостем, каждый раз другой. «Зачитай рэп хором» — слова новой песни не поют, а читают (``arrange.rap_crew``).
"""

from __future__ import annotations

import logging
import math
import random
import time
from dataclasses import replace
from typing import Any, Callable, Dict, Mapping, Optional, Sequence, Tuple

from rob_box_music.arrange.given_words import sing_given
from rob_box_music.arrange.song_words import AskAll, write_song
from rob_box_music.source import CACHE

from .choir_find import Found, Tune, asked_piece, known_tune, piece_of, said_title, spoken_name
from .choir_group import solemn
from .choir_judge import Judge
from .choir_pick import pick, recital_name, sings_recited
from .choir_request import EITHER, NEW, TITLE_WORDS_MAX, TOPIC, ChoirRequest, choir_request
from .choir_say import Listener, file_text, missing_text, new_text, refusal_text, row_text, wait_text, written_text
from .coming_order import ComingOrder
from .engine_tools import SOURCE_DECLINED, classic_outcome, play_bridged, tool_result, unstage
from .gen import beasts
from .gen.choir import KIND, ChoirPiece, ChoirTrack
from .gen.choir_words import song_piece
from .gen.song_post import SONG_FILE, song_message
from .own_song import own_song

_LOG = logging.getLogger(__name__)
WHAT = "хор не запел"
#: Что готовится у новой песни (``pending``): фраза своя, у :data:`KIND` — из каталога ожиданий.
NEW_SONG = "choir_song"
#: «Сочини и спой хором» после отказа — о том, чего не нашли, если отказ был недавно.
MISSED_S = 600.0
#: Прошлую песню отменили, а голоса с неё ещё не снять: слова пишет модель.
CANCELLED_TEXT = "Прошлую песню отменил, но голоса ещё не освободились: повтори через несколько секунд."


def deck_name(now: Mapping[str, Any]) -> str:
    """Название того, что играет: «а теперь хором» — про него. У трека без мелодии (клуб, инструментал) — пусто."""
    melody = now.get("source") in ("piece", "melody")
    known = now.get("cover") or (now.get("name") or now.get("title") if melody else "")
    return spoken_name(str(known or "")) if now.get("playing") else ""


def deck_names(tool: Any) -> Tuple[str, ...]:
    """Название того, что на деке заказа, для поиска; тихо или без мелодии — пусто."""
    name = deck_name(tool._owner.now_playing())  # noqa: SLF001 — дека заказа
    return (name,) if name else ()


def known_as(asked: ChoirRequest, tune: Tune, given: str) -> Tuple[str, ...]:
    """Под каким ещё именем новую песню найдут снова; слова на известную мелодию — по просьбе целиком."""
    if given:
        return (recital_name(given),)
    return asked.names if tune.piece else ()


def play_length(seconds: Optional[float]) -> Dict[str, float]:
    """Срок для деки; не назван — песня звучит один раз."""
    return {"seconds": seconds} if seconds else {}


def busy_text(maker: Any, order: Optional[ComingOrder], still: str) -> str:
    """Голоса заняты песней ``order``: что сказать новой просьбе. Отменённую и никому не нужную бросают — пусто."""
    if order is None or not order.needless:
        return still or "Ещё готовлю прошлую песню, подожди немного."
    return "" if maker.abandon() else CANCELLED_TEXT


def declined(message: str) -> Any:
    """Отказ с фразой кода."""
    return tool_result({"ok": False, "reason": SOURCE_DECLINED, "message": message}, WHAT)


def deck_mark(tool: Any) -> str:
    """Что на деке: сет (треки в нём меняются сами; уступил деку заказу — вернётся) или трек; тихо — пусто. Бит под
    чтение — тоже пусто: он уходит вместе с чтением, и хор, заказанный посреди рэпа, входит после него."""
    show, now = tool._dj.status(), tool._owner.now_playing()  # noqa: SLF001 — дека заказа
    if show["active"] or show.get("waiting"):
        return str(show["set_id"])
    return "" if now.get("backing") else str(now.get("track_id") or now.get("pending") or "")


class OpenDeck:
    """Дека без моста: ноты синту не по силам (вальс, «Лакримоза» на 12/8), до готовности хора звучит то, что звучало.
    Хор встаёт вместо него; за это время поставили другое или остановили музыку — остаётся на полке."""

    def __init__(self, tool: Any, play: Callable[..., Any], clock: Callable[[], float] = time.monotonic) -> None:
        self._tool, self._play, self._clock = tool, play, clock
        self._before = deck_mark(tool)
        self._ends_at = clock() + float(tool._owner.now_playing().get("remaining_s", math.inf))  # noqa: SLF001

    def on_deck(self) -> bool:
        """Дека всё та же: заказ встанет."""
        now = deck_mark(self._tool)
        ended = not now and self._clock() >= self._ends_at  # доиграло само, а не остановили
        return now == self._before or ended

    def deliver(self, track_id: str, _title: str = "", seconds: Optional[float] = None) -> bool:
        return self.on_deck() and bool(self._play(track_id, **play_length(seconds)).success)

    def fail(self) -> bool:
        return self.on_deck()


class ChoirOrder:
    """``maker`` — ``gen.choir.ChoirMaker``; ``play`` — трек библиотеки на деке; ``speak`` — реплика робота; ``ask`` —
    модель, которая пишет слова (``None`` — новых песен нет); ``post`` — сообщение в чат: (чат, текст, вид); ``judge`` —
    то ли нашлось (``None`` — верим поиску)."""

    def __init__(self, maker: Any, play: Callable[..., Any], speak: Callable[[str], Any],
                 log: Callable[[], Any] = lambda: _LOG, ask: Optional[AskAll] = None,
                 post: Optional[Callable[..., Any]] = None, judge: Optional[Judge] = None) -> None:
        self._maker, self._play, self._speak, self._log, self._ask, self._post = maker, play, speak, log, ask, post
        self._judge = judge
        self._promise, self._pending = "", KIND  # ответ идущего заказа: модель зовёт тул дважды за ход
        self._still = ""  # что сказать другой просьбе, пока песня готовится
        self._coming: Optional[ComingOrder] = None  # сам заказ: его отменяет «стоп»
        self._missed = ("", -math.inf)  # чего не нашли и когда
        self._guests = beasts.Guests(random.Random())

    def start(self, tool: Any, text: str, heard: Optional[str], turn: Optional[str], chat: Optional[str] = None,
              recited: str = "") -> Any:
        """``tool`` — ``RequestMusicTool``: у него поиск мелодии и мост; ``turn`` — ход просьбы, ``chat`` — его чат;
        ``recited`` — что робот читает или только что прочёл."""
        if self._maker.ordered_in(turn):
            return tool_result({"ok": True, "pending": self._pending, "source_message": self._promise}, WHAT)
        asked, deck = choir_request(text, heard), deck_names(tool)
        to = Listener(chat or "", asked.file, asked.seconds)
        given = recited if sings_recited(asked, deck) else ""
        ready, names = pick(self._maker, asked, deck, given, tool._seed,  # noqa: SLF001 — кубик заказа
                            lambda: not self._cannot())
        self._log().info(f"🎶 [choir] просьба: {asked.how} названия={list(asked.names)} тема={asked.topic!r} "
                         f"мелодия={asked.tune!r} прочитанное={len(given)} зн срок={asked.seconds} файл={asked.file} "
                         f"кто={asked.performer or 'хор'} готовый={ready['id'] if ready else '—'} ноты={list(names)}")
        if ready is not None:
            return self._sing(ready, to)
        why = self._cannot()
        if why:
            return declined(why)
        if given or asked.how in (NEW, TOPIC):
            return self._compose(tool, asked, turn, to, given=given)
        return self._order(tool, asked, names, turn, to)

    def knows(self, said: str) -> bool:
        """Песню, которую просят спеть или включить по имени, хор уже пел (:mod:`.own_song`)."""
        return own_song(self._maker, said) is not None

    def sing_own(self, said: str, chat: Optional[str] = None) -> Any:
        """«Спой весну» без слова «хором»: песня с этим названием уже спета — играет она. Нет её — ``None``."""
        row = own_song(self._maker, said)
        return self._sing(row, Listener(chat or "")) if row is not None else None

    def _cannot(self) -> str:
        """Фраза, почему новую песню сейчас не спеть; пусто — можно."""
        busy = busy_text(self._maker, self._coming, self._still) if self._maker.busy() else ""
        why = "" if busy else self._maker.refusal()
        return busy or (refusal_text(why) if why else "")

    def _sing(self, row: Mapping[str, Any], to: Listener) -> Any:
        """Готовый хор — на деку, запись — в чат."""
        track_id, title = str(row["id"]), str(row.get("prompt") or "")
        self._send_file(to, track_id, title)
        played = self._play(track_id, **play_length(to.seconds))
        data = dict(played.data or {})
        if not played.success:
            return tool_result({"ok": False, "reason": "cache_play_failed",
                                "detail": played.error or data.get("reason")}, WHAT)
        return tool_result({**data, "ok": True, "source": CACHE, "title": title,
                            "source_message": row_text(row) + file_text(to)}, WHAT)

    def _order(self, tool: Any, asked: ChoirRequest, names: Sequence[str], turn: Optional[str], to: Listener) -> Any:
        """Найти ноты названного и раскладывать в фоне; ту же мелодию пока играет синт, если она ему по силам."""
        try:
            found = next(filter(None, (asked_piece(tool, name, self._judge) for name in names)), None)
        except Exception as exc:  # noqa: BLE001 — сбой поиска говорит отказ, музыка на деке играет дальше
            self._log().error(f"❌ [choir] поиск {list(names)}: {type(exc).__name__}: {exc}")
            return declined(refusal_text("internal"))
        if found is None:
            return self._missing(tool, asked, names, turn, to)
        piece = replace(piece_of(tool, found[0], names), singer=asked.singer)
        ready = self._maker.ready(piece)
        if ready is not None:
            return self._sing(ready, to)
        said = said_title(piece.title, piece.names) or piece.source_id
        answer = {"pending": KIND, "source_message": wait_text(said, found[0].found)}
        if asked.singer:  # у зверя — своя фраза, а не общая про хор
            answer = {"pending": NEW_SONG, "title": piece.title,
                      "source_message": beasts.wait_text(asked.singer, said, found[0].found)}
        elif not solemn(piece.names):
            piece = replace(piece, guest=self._guests.next())
        return self._launch(tool, said, lambda _order: piece, turn, found, to, answer,
                            f"Ещё раскладываю на голоса «{said}»")

    def _missing(self, tool: Any, asked: ChoirRequest, names: Sequence[str], turn: Optional[str], to: Listener) -> Any:
        """Нот нет: тема — сочинить, название — отказ, а сочинить — по просьбе."""
        if asked.how == EITHER:
            return self._compose(tool, asked, turn, to, searched=True)
        self._missed = (names[0], time.monotonic())
        offer = " Скажи «сочини и спой хором» — придумаю свою." if self._ask else ""
        return declined(missing_text(names, self._maker.shelf()) + offer)

    def _compose(self, tool: Any, asked: ChoirRequest, turn: Optional[str], to: Listener,
                 searched: bool = False, given: str = "") -> Any:
        """Новая песня: слова и голоса — в фоне. На деке пока её мелодия, если она известна, или то, что звучало.
        ``given`` — слова уже есть: их робот только что читал."""
        if self._ask is None:
            return declined(refusal_text("words"))
        missed, at = self._missed
        topic = "" if given else asked.topic or (missed if time.monotonic() - at < MISSED_S else "")
        tune = self._tune(tool, asked.tune)

        def source(order: ComingOrder) -> Optional[ChoirPiece]:
            song = sing_given(self._ask, asked.said, given) if given else write_song(self._ask, asked.said, topic)
            if song is None or order.needless:  # отменили, пока сочинялись слова: петь её некому
                return None
            piece = song_piece(song, topic, to.seconds, tune.piece, known_as(asked, tune, given))
            self._tell(to, written_text(piece.title, bool(given), asked.rap))
            return replace(piece, rap=asked.rap, guest=self._guests.next())

        about = f"«{topic}»" if topic and len(topic.split()) <= TITLE_WORDS_MAX else "песню"
        return self._launch(tool, topic or "новая песня", source, turn, tune.found, to, {
            "pending": NEW_SONG, "title": topic,
            "source_message": new_text(topic, tune, bool(given), asked.rap, searched)}, f"Ещё сочиняю {about}")

    def _tune(self, tool: Any, name: str) -> Tune:
        """Известная мелодия новой песни; не просили или не вышло — своя."""
        try:
            return known_tune(tool, name, self._judge) if name else Tune()
        except Exception as exc:  # noqa: BLE001 — сбой поиска песню не отменяет: мелодия будет своя
            self._log().error(f"❌ [choir] мелодия «{name}»: {type(exc).__name__}: {exc}")
            return Tune(why=f" Мелодию «{name}» взять не вышло — будет своя.")

    def _launch(self, tool: Any, title: str, source: Callable[[ComingOrder], Optional[ChoirPiece]],
                turn: Optional[str], found: Optional[Found], to: Listener, answer: Dict[str, Any], still: str) -> Any:
        """Песня готовится в фоне: ``source`` — что петь, ``found`` — известная мелодия, ``answer`` — ответ тула,
        ``still`` — ответ другой просьбе."""
        played, deck = self._deck_until_ready(tool, found)
        if not played.get("ok"):
            return tool_result(played, WHAT)
        answer = {**played, **answer, "source_message": answer["source_message"] + file_text(to)}
        order = tool._owner.coming.begin(title, deck, to.sent)  # noqa: SLF001 — дека заказа
        if not self._maker.launch(title, lambda: source(order), turn, lambda made: self.done(made, order, to)):
            order.fail()
            return declined(self._cannot() or refusal_text("internal"))
        self._promise, self._pending = answer["source_message"], answer["pending"]
        self._still, self._coming = f"{still}, подожди немного.", order
        return tool_result(answer, WHAT)

    def _deck_until_ready(self, tool: Any, found: Optional[Found]) -> Tuple[Dict[str, Any], Any]:
        """Что звучит до готовности: мелодия песни синтом (``BridgeHold``); она новая или синту не по силам — то, что
        играло. ``(результат, дека)``."""
        if found is None:
            return {"ok": True}, OpenDeck(tool, self._play)
        pick, played = found
        if not pick.found:
            return {"ok": True, "title": pick.title, "melody_id": pick.melody_id}, OpenDeck(tool, self._play)
        staged = classic_outcome(tool._owner, pick.query, (pick, played, [], 1), None)  # noqa: SLF001
        program, once, row, model = unstage(staged)
        result, hold = play_bridged(tool, program, staged, (model, once), True)
        if result.get("ok"):
            tool._started(row, model)  # noqa: SLF001
        return result, hold

    def done(self, made: ChoirTrack, order: ComingOrder, to: Listener = Listener()) -> None:
        """Песня готова или не вышла: хор входит на деку сам, без речи поверх входа; запись — в чат, если просили.
        Заказ отменили — ни звука, ни слов."""
        if made.reason:
            if order.fail() or (to.chat and not order.needless):
                self._tell(to, refusal_text(made.reason))
            return
        self._send_file(to, made.track_id, made.title)
        if not order.deliver(made.track_id, made.title, **play_length(to.seconds)):
            self._log().info(f"🎶 [choir] {made.track_id} «{made.title}» готов, его уже не ждут: лежит в библиотеке")

    def _tell(self, to: Listener, text: str) -> None:
        """Реплика заказа — туда, откуда просили."""
        chat = bool(to.chat and self._post)
        self._send(lambda: self._post(to.chat, text) if chat else self._speak(text), "реплика не сказана")

    def _send_file(self, to: Listener, track_id: str, title: str) -> None:
        if to.sent and self._post:
            song = song_message(track_id, title, KIND)
            self._send(lambda: self._post(to.chat, song, SONG_FILE), "запись не отправлена")

    def _send(self, send: Callable[[], Any], failed: str) -> None:
        try:
            send()
        except Exception as exc:  # noqa: BLE001 — реплика и файл не роняют поток с песней
            self._log().warning(f"⚠️ [choir] {failed}: {type(exc).__name__}: {exc}")


__all__ = ["ChoirOrder", "NEW_SONG", "OpenDeck", "SONG_FILE", "deck_name", "declined"]
