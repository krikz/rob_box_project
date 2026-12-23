"""«Спой хором …» (#5542): мелодия из библиотеки робота голосами Химеры.

Слово Шифу 23.12: «спой хором инспектор гаджет, он почему-то не берет мелодию инспектор гаджета, хотя она у него точно
есть» — на «спой» робот сочинял стишок под случайный бит. Теперь название ищет тот же поиск, что у «сыграй …», поют
найденные ноты. Готовый хор играет сразу; нового ждать минуту-другую — всё это время ту же мелодию держит синт
(``BridgeHold``), хор входит на такте. Не нашлось — честный отказ, а не похожая мелодия: минуту раскладывать не то, что
просили, незачем.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Callable, Dict, Mapping, Optional, Sequence, Tuple

from rob_box_dialog.choir_ask import choir_name
from rob_box_dialog.words import name_tokens
from rob_box_music.request_slots import RequestSlots
from rob_box_music.source import CACHE
from rob_box_music.works import SCORE, key_slot

from .classic import ClassicPick
from .engine_tools import SOURCE_DECLINED, classic_outcome, play_bridged, tool_result, unstage
from .gen.choir import KIND, ChoirPiece, ChoirTrack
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


def spoken_name(text: str) -> str:
    """Название в одном написании для тегов и поиска: строчные слова без знаков, «ё» — «е»."""
    return " ".join(name_tokens(text or ""))


def asked_names(text: str, heard: Optional[str]) -> Tuple[str, ...]:
    """Названия просьбы: слова модели (``text`` тула), затем слова человека; без повторов и пустых."""
    return tuple(dict.fromkeys(name for name in (choir_name(text or ""), choir_name(heard or "")) if name))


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


def missing_text(names: Sequence[str], shelf: Sequence[Mapping[str, Any]]) -> str:
    """Нот названного нет: что искали и что хором уже готово."""
    offered = ", ".join(f"«{row['prompt']}»" for row in list(shelf)[:OFFERED])
    return f"Не нашёл ноты «{names[0]}»." + (f" Хором готово: {offered}." if offered else "")


def refusal_text(reason: str) -> str:
    """Новую песню не спеть: причина (``ChoirMaker.refusal`` или провал заказа) словами."""
    known = {"no_library": "библиотека песен недоступна", "no_track": "запись не сохранилась",
             "render": "голоса не собрались", "internal": "внутренний сбой"}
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

    def __init__(self, tool: Any, play: Callable[[str], Any], clock: Callable[[], float] = time.monotonic) -> None:
        self._tool, self._play, self._clock = tool, play, clock
        self._before = deck_mark(tool)
        self._ends_at = clock() + float(tool._owner.now_playing().get("remaining_s", math.inf))  # noqa: SLF001

    def _ours(self) -> bool:
        now = deck_mark(self._tool)
        ended = not now and self._clock() >= self._ends_at  # доиграло само, а не остановили
        return now == self._before or ended

    def deliver(self, track_id: str, _title: str = "") -> bool:
        return self._ours() and bool(self._play(track_id).success)

    def fail(self) -> bool:
        return self._ours()


class ChoirOrder:
    """``maker`` — ``gen.choir.ChoirMaker``; ``play`` — трек библиотеки на деке; ``speak`` — реплика робота."""

    def __init__(self, maker: Any, play: Callable[[str], Any], speak: Callable[[str], Any],
                 log: Callable[[], Any] = lambda: _LOG) -> None:
        self._maker, self._play, self._speak, self._log = maker, play, speak, log
        self._promise = ""  # фраза идущего заказа: модель зовёт тул дважды за ход

    def start(self, tool: Any, text: str, heard: Optional[str], turn: Optional[str]) -> Any:
        """``tool`` — ``RequestMusicTool``: у него поиск мелодии и мост; ``turn`` — ход просьбы."""
        if self._maker.ordered_in(turn):
            return tool_result({"ok": True, "pending": KIND, "source_message": self._promise}, WHAT)
        names = asked_names(text, heard)
        ready = self._maker.named(names) if names else self._unnamed(heard or text, self._deck(tool))
        names = names or self._deck(tool) or (FIRST_SONG,)
        self._log().info(f"🎶 [choir] просьба: названия={list(names)} готовый={ready['id'] if ready else '—'}")
        if ready is not None:
            return self._sing(ready)
        why = self._cannot()
        return declined(why) if why else self._order(tool, names, turn)

    @staticmethod
    def _deck(tool: Any) -> Tuple[str, ...]:
        name = deck_name(tool._owner.now_playing())  # noqa: SLF001 — заказ того же тула
        return (name,) if name else ()

    def _unnamed(self, said: str, deck: Tuple[str, ...]) -> Optional[Dict[str, Any]]:
        """Готовый хор без названия: повтор, затем то, что играет, затем давно не петый. ``None`` — раскладывать."""
        if AGAIN_WORDS & set(name_tokens(said)):
            again = self._maker.last()
            if again is not None:
                return again
        return self._maker.named(deck) if deck else self._maker.fresh()

    def _cannot(self) -> str:
        """Фраза, почему новую песню сейчас не разложить; пусто — можно."""
        busy = self._maker.busy()
        if busy:
            return f"Ещё раскладываю на голоса «{busy}», подожди немного."
        why = self._maker.refusal()
        return refusal_text(why) if why else ""

    def _sing(self, row: Mapping[str, Any]) -> Any:
        """Готовый хор — на деку."""
        played, title = self._play(str(row["id"])), str(row.get("prompt") or "")
        data = dict(played.data or {})
        if not played.success:
            return tool_result({"ok": False, "reason": "cache_play_failed",
                                "detail": played.error or data.get("reason")}, WHAT)
        return tool_result({**data, "ok": True, "source": CACHE, "title": title, "source_message": ready_text(title)},
                           WHAT)

    def _order(self, tool: Any, names: Sequence[str], turn: Optional[str]) -> Any:
        """Найти ноты названного и раскладывать в фоне; ту же мелодию пока играет синт, если она ему по силам."""
        try:
            found = next(filter(None, (asked_piece(tool, name) for name in names)), None)
        except Exception as exc:  # noqa: BLE001 — сбой поиска говорит отказ, музыка на деке играет дальше
            self._log().error(f"❌ [choir] поиск {list(names)}: {type(exc).__name__}: {exc}")
            return declined(refusal_text("internal"))
        if found is None:
            return declined(missing_text(names, self._maker.shelf()))
        piece = piece_of(tool, found[0], names)
        ready = self._maker.ready(piece)
        if ready is not None:
            return self._sing(ready)
        result, deck = self._deck_until_ready(tool, *found)
        if not result.get("ok"):
            return tool_result(result, WHAT)
        self._promise = wait_text(piece.title, found[0].found)
        if not self._maker.launch(piece, turn, lambda made: self.done(made, deck)):
            deck.fail()
            return declined(self._cannot() or refusal_text("internal"))
        return tool_result({**result, "ok": True, "pending": KIND, "source_message": self._promise}, WHAT)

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

    def done(self, made: ChoirTrack, deck: Any) -> None:
        """Песня готова или не вышла: хор входит на деку сам, без речи поверх входа."""
        if made.reason:
            if deck.fail():
                self._say(refusal_text(made.reason))
        elif not deck.deliver(made.track_id, made.title):
            self._log().info(f"🎶 [choir] {made.track_id} «{made.title}» готов, на деке уже другое: лежит в библиотеке")

    def _say(self, text: str) -> None:
        try:
            self._speak(text)
        except Exception as exc:  # noqa: BLE001 — реплика не роняет поток
            self._log().warning(f"⚠️ [choir] реплика не сказана: {type(exc).__name__}: {exc}")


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


__all__ = ["ChoirOrder", "NAME_WAIT_S", "OpenDeck", "asked_names", "asked_piece", "deck_name", "missing_text",
           "piece_of", "ready_text", "refusal_text", "spoken_name", "wait_text"]
