"""«Спой хором …» (#5542): мелодия из библиотеки робота голосами Химеры или новая песня со словами.

Слово Шифу 23.12: «спой хором инспектор гаджет, он почему-то не берет мелодию инспектор гаджета, хотя она у него точно
есть» — на «спой» робот сочинял стишок под случайный бит. Теперь название ищет тот же поиск, что у «сыграй …», поют
найденные ноты. Готовый хор играет сразу; нового ждать минуту-другую — всё это время ту же мелодию держит синт
(``BridgeHold``), хор входит на такте. Не нашлось — честный отказ, а не похожая мелодия: минуту раскладывать не то, что
просили, незачем.

Просят сочинить («придумай песню про … и спой хором») или вместо названия — рассказ, о чём петь: слова пишет модель
(:mod:`.gen.choir_words`), мелодию, гармонию и форму — код (``rob_box_music.arrange.new_song``). Что просят, разбирает
:mod:`.choir_request`: там же срок («на пять минут») и просьба прислать файл в чат.
"""

from __future__ import annotations

import json
import logging
import math
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, Mapping, Optional, Sequence, Tuple

from rob_box_dialog.words import name_tokens
from rob_box_music.arrange.song_words import AskAll, write_song
from rob_box_music.request_slots import RequestSlots
from rob_box_music.source import CACHE
from rob_box_music.works import SCORE, key_slot

from .choir_request import EITHER, NEW, TITLE_WORDS_MAX, TOPIC, ChoirRequest, choir_request
from .classic import ClassicPick
from .engine_tools import SOURCE_DECLINED, classic_outcome, play_bridged, tool_result, unstage
from .gen.choir import KIND, ChoirPiece, ChoirTrack
from .gen.choir_words import song_piece
from .theme_grounding import title_without_engine

_LOG = logging.getLogger(__name__)
WHAT = "хор не запел"
#: Хор без названия, когда ни одного готового нет: песня, которую владелец послушал и принял 23.12.
FIRST_SONG = "инспектор гаджет"
#: «Ещё раз хором»: повторить тот, что звучал последним.
AGAIN_WORDS = frozenset(("еще", "снова", "опять", "повтори", "повторите", "повторить"))
#: Сколько готовых песен назвать, когда названную не нашли.
OFFERED = 3
#: Сколько секунд ждать LLM, когда названия нет в архиве («щедрик», «лакримоза»): хор и так готовится минуту.
NAME_WAIT_S = 5.0
#: Что готовится у новой песни (``pending``): фраза своя, у :data:`KIND` — из каталога ожиданий.
NEW_SONG = "choir_song"
#: Вид сообщения чату с записью песни: файл по нему шлёт бот (``rob_box_telegram.song_file``).
SONG_FILE = "song"
#: «Сочини и спой хором» после отказа — о том, чего не нашли, если отказ был недавно.
MISSED_S = 600.0


@dataclass(frozen=True)
class Listener:
    """Кому поют: ``chat`` — чат Телеграма, откуда просят (голосом — пусто); ``file`` — прислать запись; ``seconds`` —
    сколько петь (не названо — один раз)."""

    chat: str = ""
    file: bool = False
    seconds: Optional[float] = None


def spoken_name(text: str) -> str:
    """Название в одном написании для тегов и поиска: строчные слова без знаков, «ё» — «е»."""
    return " ".join(name_tokens(text or ""))


def deck_name(now: Mapping[str, Any]) -> str:
    """Название того, что играет: «а теперь хором» — про него. У трека без мелодии (клуб, инструментал) — пусто."""
    melody = now.get("source") in ("piece", "melody")
    known = now.get("cover") or (now.get("name") or now.get("title") if melody else "")
    return spoken_name(str(known or "")) if now.get("playing") else ""


def ready_text(title: str) -> str:
    return f"Пою хором «{title}»." if title else "Пою хором."


def wait_text(title: str, melody: bool = True) -> str:
    """Обещание хора; ``melody`` — пока он готовится, те же ноты играет синт."""
    return (f"Раскладываю «{title}» на голоса — через минуту-другую спою хором"
            + (", а пока послушай мелодию." if melody else "."))


def compose_text(asked: ChoirRequest, searched: bool = False) -> str:
    """Обещание новой песни; ``searched`` — сначала искали готовую."""
    lead = "Готовой песни такой нет — сочиняю свою" if searched else "Сочиняю новую песню"
    tune = f" На мелодию «{asked.tune}» новые слова пока не кладу — будет своя." if asked.tune else ""
    return f"{lead}, через минуту-другую спою хором.{tune}"


def file_text(to: Listener) -> str:
    """Что будет с записью, которую просят прислать."""
    if not to.file:
        return ""
    return " Файл пришлю сюда." if to.chat else " Файл присылаю только в Телеграм — попроси меня там."


def play_length(seconds: Optional[float]) -> Dict[str, float]:
    """Срок для деки; не назван — песня звучит один раз."""
    return {"seconds": seconds} if seconds else {}


def missing_text(names: Sequence[str], shelf: Sequence[Mapping[str, Any]]) -> str:
    """Нот названного нет: что искали и что хором уже готово."""
    offered = ", ".join(f"«{row['prompt']}»" for row in list(shelf)[:OFFERED])
    return f"Не нашёл ноты «{names[0]}»." + (f" Хором готово: {offered}." if offered else "")


def refusal_text(reason: str) -> str:
    """Новую песню не спеть: причина (``ChoirMaker.refusal`` или провал заказа) словами."""
    known = {"no_library": "библиотека песен недоступна", "no_track": "запись не сохранилась",
             "render": "голоса не собрались", "words": "слова не придумались", "internal": "внутренний сбой"}
    return f"Хором не вышло: {known.get(reason, 'голосовой движок не работает')}."


def declined(message: str) -> Any:
    """Отказ с фразой кода."""
    return tool_result({"ok": False, "reason": SOURCE_DECLINED, "message": message}, WHAT)


def deck_mark(tool: Any) -> str:
    """Что на деке: идущий сет (треки в нём меняются сами) или трек; тихо — пусто."""
    show, now = tool._dj.status(), tool._owner.now_playing()  # noqa: SLF001 — дека заказа
    return str(show["set_id"] if show["active"] else now.get("track_id") or now.get("pending") or "")


class OpenDeck:
    """Дека без моста: ноты синту не по силам (вальс, «Лакримоза» на 12/8), до готовности хора звучит то, что звучало.
    Хор встаёт вместо него; за это время поставили другое или остановили музыку — остаётся на полке."""

    def __init__(self, tool: Any, play: Callable[..., Any], clock: Callable[[], float] = time.monotonic) -> None:
        self._tool, self._play, self._clock = tool, play, clock
        self._before = deck_mark(tool)
        self._ends_at = clock() + float(tool._owner.now_playing().get("remaining_s", math.inf))  # noqa: SLF001

    def _ours(self) -> bool:
        now = deck_mark(self._tool)
        ended = not now and self._clock() >= self._ends_at  # доиграло само, а не остановили
        return now == self._before or ended

    def deliver(self, track_id: str, _title: str = "", seconds: Optional[float] = None) -> bool:
        return self._ours() and bool(self._play(track_id, **play_length(seconds)).success)

    def fail(self) -> bool:
        return self._ours()


class ChoirOrder:
    """``maker`` — ``gen.choir.ChoirMaker``; ``play`` — трек библиотеки на деке; ``speak`` — реплика робота; ``ask`` —
    модель, которая пишет слова (``None`` — новых песен нет); ``post`` — сообщение в чат: (чат, текст, вид)."""

    def __init__(self, maker: Any, play: Callable[..., Any], speak: Callable[[str], Any],
                 log: Callable[[], Any] = lambda: _LOG, ask: Optional[AskAll] = None,
                 post: Optional[Callable[..., Any]] = None) -> None:
        self._maker, self._play, self._speak, self._log, self._ask, self._post = maker, play, speak, log, ask, post
        self._promise, self._pending = "", KIND  # ответ идущего заказа: модель зовёт тул дважды за ход
        self._still = ""  # что сказать другой просьбе, пока песня готовится
        self._missed = ("", -math.inf)  # чего не нашли и когда

    def start(self, tool: Any, text: str, heard: Optional[str], turn: Optional[str], chat: Optional[str] = None) -> Any:
        """``tool`` — ``RequestMusicTool``: у него поиск мелодии и мост; ``turn`` — ход просьбы, ``chat`` — его чат."""
        if self._maker.ordered_in(turn):
            return tool_result({"ok": True, "pending": self._pending, "source_message": self._promise}, WHAT)
        asked, deck = choir_request(text, heard), self._deck(tool)
        to = Listener(chat or "", asked.file, asked.seconds)
        ready = self._ready(asked, deck)
        self._log().info(f"🎶 [choir] просьба: {asked.how} названия={list(asked.names)} тема={asked.topic!r} "
                         f"мелодия={asked.tune!r} срок={asked.seconds} файл={asked.file} "
                         f"готовый={ready['id'] if ready else '—'}")
        if ready is not None:
            return self._sing(ready, to)
        why = self._cannot()
        if why:
            return declined(why)
        if asked.how in (NEW, TOPIC):
            return self._compose(tool, asked, turn, to)
        return self._order(tool, asked, asked.names or deck or (FIRST_SONG,), turn, to)

    @staticmethod
    def _deck(tool: Any) -> Tuple[str, ...]:
        name = deck_name(tool._owner.now_playing())  # noqa: SLF001 — заказ того же тула
        return (name,) if name else ()

    def _ready(self, asked: ChoirRequest, deck: Tuple[str, ...]) -> Optional[Dict[str, Any]]:
        """Готовый хор просьбы; просят сочинить — всегда новый."""
        if asked.how == NEW:
            return None
        return self._maker.named(asked.names) if asked.names else self._unnamed(asked.said, deck)

    def _unnamed(self, said: str, deck: Tuple[str, ...]) -> Optional[Dict[str, Any]]:
        """Готовый хор без названия: повтор, затем то, что играет, затем давно не петый. ``None`` — раскладывать."""
        if AGAIN_WORDS & set(name_tokens(said)):
            again = self._maker.last()
            if again is not None:
                return again
        return self._maker.named(deck) if deck else self._maker.fresh()

    def _cannot(self) -> str:
        """Фраза, почему новую песню сейчас не спеть; пусто — можно."""
        if self._maker.busy():
            return self._still or "Ещё готовлю прошлую песню, подожди немного."
        why = self._maker.refusal()
        return refusal_text(why) if why else ""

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
                            "source_message": ready_text(title) + file_text(to)}, WHAT)

    def _order(self, tool: Any, asked: ChoirRequest, names: Sequence[str], turn: Optional[str], to: Listener) -> Any:
        """Найти ноты названного и раскладывать в фоне; ту же мелодию пока играет синт, если она ему по силам."""
        try:
            found = next(filter(None, (asked_piece(tool, name) for name in names)), None)
        except Exception as exc:  # noqa: BLE001 — сбой поиска говорит отказ, музыка на деке играет дальше
            self._log().error(f"❌ [choir] поиск {list(names)}: {type(exc).__name__}: {exc}")
            return declined(refusal_text("internal"))
        if found is None:
            return self._missing(tool, asked, names, turn, to)
        piece = piece_of(tool, found[0], names)
        ready = self._maker.ready(piece)
        if ready is not None:
            return self._sing(ready, to)
        result, deck = self._deck_until_ready(tool, *found)
        if not result.get("ok"):
            return tool_result(result, WHAT)
        title = piece.title or piece.source_id
        return self._launch(title, lambda: piece, turn, deck, to, {
            **result, "ok": True, "pending": KIND, "source_message": wait_text(piece.title, found[0].found)
        }, f"Ещё раскладываю на голоса «{title}»")

    def _missing(self, tool: Any, asked: ChoirRequest, names: Sequence[str], turn: Optional[str], to: Listener) -> Any:
        """Нот нет: тема — сочинить, название — отказ, а сочинить — по просьбе."""
        if asked.how == EITHER:
            return self._compose(tool, asked, turn, to, searched=True)
        self._missed = (names[0], time.monotonic())
        offer = " Скажи «сочини и спой хором» — придумаю свою." if self._ask else ""
        return declined(missing_text(names, self._maker.shelf()) + offer)

    def _compose(self, tool: Any, asked: ChoirRequest, turn: Optional[str], to: Listener,
                 searched: bool = False) -> Any:
        """Новая песня: слова и голоса — в фоне, на деке пока звучит то, что звучало."""
        if self._ask is None:
            return declined(refusal_text("words"))
        missed, at = self._missed
        topic = asked.topic or (missed if time.monotonic() - at < MISSED_S else "")

        def source() -> Optional[ChoirPiece]:
            song = write_song(self._ask, asked.said, topic)
            if song is None:
                return None
            piece = song_piece(song, topic)
            self._tell(to, f"Придумал: «{piece.title}». Распеваемся.")
            return piece

        about = f"«{topic}»" if topic and len(topic.split()) <= TITLE_WORDS_MAX else "песню"
        return self._launch(topic or "новая песня", source, turn, OpenDeck(tool, self._play), to, {
            "ok": True, "pending": NEW_SONG, "title": topic, "source_message": compose_text(asked, searched)
        }, f"Ещё сочиняю {about}")

    def _launch(self, title: str, source: Callable[[], Optional[ChoirPiece]], turn: Optional[str], deck: Any,
                to: Listener, answer: Dict[str, Any], still: str) -> Any:
        """Песня готовится в фоне: ``source`` — что петь, ``answer`` — ответ тула, ``still`` — ответ другой просьбе."""
        answer = {**answer, "source_message": answer["source_message"] + file_text(to)}
        if not self._maker.launch(title, source, turn, lambda made: self.done(made, deck, to)):
            deck.fail()
            return declined(self._cannot() or refusal_text("internal"))
        self._promise, self._pending = answer["source_message"], answer["pending"]
        self._still = f"{still}, подожди немного."
        return tool_result(answer, WHAT)

    def _deck_until_ready(self, tool: Any, pick: ClassicPick, played: Dict[str, Any]) -> Tuple[Dict[str, Any], Any]:
        """Что звучит до готовности: та же мелодия синтом (``BridgeHold``) или то, что играло. ``(результат, дека)``."""
        if not pick.found:
            return {"ok": True, "title": pick.title, "melody_id": pick.melody_id}, OpenDeck(tool, self._play)
        staged = classic_outcome(tool._owner, pick.query, (pick, played, [], 1), None)  # noqa: SLF001
        program, once, row, model = unstage(staged)
        tool._dj.close_set("request_music")  # noqa: SLF001 — деку снимаем только под собранный заказ
        result, hold = play_bridged(tool, program, staged, (model, once), True)
        if result.get("ok"):
            tool._started(row, model)  # noqa: SLF001
        return result, hold

    def done(self, made: ChoirTrack, deck: Any, to: Listener = Listener()) -> None:
        """Песня готова или не вышла: хор входит на деку сам, без речи поверх входа; запись — в чат, если просили."""
        if made.reason:
            if deck.fail() or to.chat:
                self._tell(to, refusal_text(made.reason))
            return
        self._send_file(to, made.track_id, made.title)
        if not deck.deliver(made.track_id, made.title, **play_length(to.seconds)):
            self._log().info(f"🎶 [choir] {made.track_id} «{made.title}» готов, на деке уже другое: лежит в библиотеке")

    def _tell(self, to: Listener, text: str) -> None:
        """Реплика заказа — туда, откуда просили."""
        chat = bool(to.chat and self._post)
        self._send(lambda: self._post(to.chat, text) if chat else self._speak(text), "реплика не сказана")

    def _send_file(self, to: Listener, track_id: str, title: str) -> None:
        if to.file and to.chat and self._post:
            song = json.dumps({"id": track_id, "title": title}, ensure_ascii=False)
            self._send(lambda: self._post(to.chat, song, SONG_FILE), "запись не отправлена")

    def _send(self, send: Callable[[], Any], failed: str) -> None:
        try:
            send()
        except Exception as exc:  # noqa: BLE001 — реплика и файл не роняют поток с песней
            self._log().warning(f"⚠️ [choir] {failed}: {type(exc).__name__}: {exc}")


def asked_piece(tool: Any, name: str) -> Optional[Tuple[ClassicPick, Dict[str, Any]]]:
    """Пьеса названия — поиск, что у «сыграй …», но без подмены похожей (``PieceChain.asked``). Слова, которых архив не
    знает, разбирает LLM; не разобрала — ``None``."""
    work, key = key_slot(title_without_engine(name))
    parser = tool._slots  # noqa: SLF001 — разбор названия того же тула
    slots = parser.parse(f"сыграй {name}", work, wait_s=NAME_WAIT_S) if parser else RequestSlots(work, work=work)
    if slots.doubt:
        return None
    return tool._pieces.asked(slots.query, key, tool._seed(), slots.work_confirmed)  # noqa: SLF001


def piece_of(tool: Any, pick: ClassicPick, names: Sequence[str]) -> ChoirPiece:
    """Ноты найденной пьесы (рингтон или партитура) и названия, по которым её найдут снова."""
    title, source_id = str(pick.title or ""), str(pick.melody_id)
    known = tuple(dict.fromkeys(name for name in (*names, spoken_name(title)) if name))
    if pick.source == SCORE:
        path, genres = tool._dj._scores.source(source_id)  # noqa: SLF001
        return ChoirPiece(title, source_id, known, score=str(path), genres=genres, work=pick.work)
    return ChoirPiece(title, source_id, known, record=tool._pieces.record(source_id), work=pick.work)  # noqa: SLF001


__all__ = ["ChoirOrder", "Listener", "NAME_WAIT_S", "NEW_SONG", "OpenDeck", "SONG_FILE", "asked_piece",
           "compose_text", "deck_name", "file_text", "missing_text", "piece_of", "ready_text", "refusal_text",
           "spoken_name", "wait_text"]
