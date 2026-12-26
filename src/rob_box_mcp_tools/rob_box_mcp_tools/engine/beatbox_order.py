"""«Зачитай битбокс» (#5542): номер, который робот поёт себе сам, и петля — под рэп робота или самого человека.

Слово Шифу 12.12: «хотел бы раскрыть потенциал химеры в акапелле, битбоксе». Раньше на эту просьбу звучал один из трёх
клипов по шесть секунд. Теперь номер звучит секунд сорок: удары, тарелочки, бас, подпевки, сбивка, всё сразу — ртом.
Готовый номер играет сразу, а пока он звучит, робот поёт следующий, чтобы два раза подряд одно и то же не играть. Срок
человека («на минуту») закладывается в номер, стиль («быстрый», «бутсы и кошки») называет он же.

Петля — подложка рэпа (``request_music(intent=backing, mood=beatbox)``, :meth:`BeatboxOrder.stage`) и бит для человека:
«сделай битбокс, я зачитаю». Поёт её робот один раз, в фоне после запуска (:meth:`BeatboxOrder.stock`): к просьбе она
должна лежать готовой, бит под чтение ждут шесть секунд. Нет её ещё — рэп идёт под обычный бит.

Номер, который ещё поётся, «стоп» отменяет, как хор (:mod:`.coming_order`).
"""

from __future__ import annotations

import logging
import random
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from rob_box_dialog.beatbox_ask import beat_for_reader
from rob_box_dialog.words import has_word, name_tokens
from rob_box_music.render.audio import render_audio

from .choir_order import OpenDeck, declined
from .choir_request import without_file
from .choir_say import Listener, file_text, refusal_text
from .coming_order import ComingOrder
from .engine_tools import tool_result
from .gen.audio import AudioUnavailable, audio_track
from .gen.beatbox import KIND, LOOP_STYLE, TITLES, BeatPiece
from .gen.choir import ChoirMaker, ChoirTrack
from .gen.song_post import SONG_FILE, song_message

_LOG = logging.getLogger(__name__)
WHAT = "битбокс не зазвучал"
#: Стиль → основы слов, которыми его просят.
STYLE_WORDS: Mapping[str, Tuple[str, ...]] = {
    "fast": ("быстр", "скорост", "шустр", "бешен", "драм", "джангл"),
    "house": ("бутс", "кошк", "хаус", "клубн", "танцевальн", "техно"),
    "groove": ("качающ", "кач", "хип", "олдскул", "медленн", "плавн", "рэп"),
}
#: «Повтори битбокс», «тот же», «ещё раз» — прошлый; «ещё битбокс» — другой.
REPEAT_WORDS = frozenset(("повтори", "повторите", "повторить", "снова", "опять"))
REPEAT_PAIRS = frozenset((("еще", "раз"), ("тот", "же"), ("такой", "же")))
#: Готовый номер годится под срок человека, если расходится с ним не больше, секунд.
CLOSE_S = 8.0
#: Номера без названного срока — такие и ищутся на полке, секунд: названные под срок другому не годятся.
USUAL_S = (28.0, 55.0)
#: Сколько держать бит человеку, который читает сам и срока не назвал, секунд.
READER_S = 180.0
#: Петель под рэп: две, чтобы два рэпа подряд шли под разный бит. Зерно — тоника и рисунок баса.
LOOP_SEEDS = (0, 1)
#: Номеров на полке не больше: старые игранные и не отмеченные человеком уходят.
KEPT = 12

READY_TEXT = "Погнали!"
SOON_TEXT = "Разминаю губы, сейчас забитбоксю."
STILL_TEXT = "Ещё разминаюсь, подожди немного."
READER_TEXT = "Держу бит. Читай!"


@dataclass(frozen=True)
class BeatRequest:
    """Что просят: ``style`` — пусто, если на выбор; ``seconds`` — срок; ``reader`` — бит для чтения самого человека;
    ``again`` — тот же номер; ``file`` — прислать запись в чат."""

    style: str = ""
    seconds: Optional[float] = None
    reader: bool = False
    again: bool = False
    file: bool = False


def beat_request(text: str) -> BeatRequest:
    """Слова человека → :class:`BeatRequest`: по таблицам, без модели (ADR-0148)."""
    from rob_box_voice.core.set_length_words import split_play_time  # в ходе: ядро импортируется и без голоса

    seconds, said = split_play_time(text or "")
    said, file = without_file(said)
    words = name_tokens(said)
    again = bool(REPEAT_WORDS & set(words) or REPEAT_PAIRS & set(zip(words, words[1:])))
    style = next((name for name, stems in STYLE_WORDS.items() if has_word(said, stems)), "")
    return BeatRequest(style, seconds, beat_for_reader(said), again, file)


def seconds_of(row: Mapping[str, Any]) -> float:
    return float(row.get("duration_ms") or 0) / 1000.0


class BeatboxOrder:
    """``numbers`` и ``loops`` — ``gen.beatbox.BeatMaker`` и ``LoopMaker``; ``play`` — трек библиотеки на деке;
    ``speak`` — реплика робота; ``post`` — сообщение в чат: (чат, текст, вид); ``library`` — кэш музыки."""

    def __init__(self, numbers: ChoirMaker, loops: ChoirMaker, play: Callable[..., Any], speak: Callable[[str], Any],
                 library: Callable[[], Any], log: Callable[[], Any] = lambda: _LOG,
                 post: Optional[Callable[..., Any]] = None, chance: Optional[random.Random] = None) -> None:
        self._numbers, self._loops, self._play, self._speak = numbers, loops, play, speak
        self._library, self._log, self._post = library, log, post
        self._chance = chance or random.Random()

    # ── заказ человека ──
    def start(self, tool: Any, text: str, turn: Optional[str], chat: Optional[str] = None) -> Any:
        """``tool`` — ``RequestMusicTool``: у него дека; ``turn`` — ход просьбы, ``chat`` — его чат."""
        if self._numbers.ordered_in(turn):  # модель зовёт тул дважды за ход
            return tool_result({"ok": True, "pending": KIND, "source_message": SOON_TEXT}, WHAT)
        asked = beat_request(text)
        to = Listener(chat or "", asked.file, asked.seconds)
        row = self._ready(asked)
        self._log().info(f"🎤 [beatbox] просьба: стиль={asked.style or '—'} срок={asked.seconds} "
                         f"бит_человеку={asked.reader} повтор={asked.again} файл={asked.file} "
                         f"готовый={row['id'] if row else '—'}")
        if row is not None:
            return self._sing(row, asked, to)
        return self._launch(tool, asked, turn, to)

    def _ready(self, asked: BeatRequest) -> Optional[Dict[str, Any]]:
        """Готовая запись: петля для чтеца, прошлый номер или тот, которого давно не было."""
        if asked.reader:
            return next(iter(self._loops.shelf()), None)
        if asked.again:
            last = self._numbers.last()
            if last is not None:
                return last
        low, high = USUAL_S if asked.seconds is None else (asked.seconds - CLOSE_S, asked.seconds + CLOSE_S)
        return next((row for row in self._numbers.shelf() if int(row.get("rating") or 0) >= 0
                     and low <= seconds_of(row) <= high and (not asked.style or asked.style in row["tags"])), None)

    def _sing(self, row: Mapping[str, Any], asked: BeatRequest, to: Listener) -> Any:
        """Запись — на деку и в чат; пока она звучит, поётся следующая."""
        track_id, title = str(row["id"]), str(row.get("title") or "")
        self._send_file(to, track_id, title)
        played = self._play(track_id, **({"seconds": asked.seconds or READER_S} if asked.reader else {}))
        data = dict(played.data or {})
        if not played.success:
            return tool_result({"ok": False, "reason": "cache_play_failed",
                                "detail": played.error or data.get("reason")}, WHAT)
        self.stock()
        said = READER_TEXT if asked.reader else READY_TEXT
        return tool_result({**data, "ok": True, "title": title, "source_message": said + file_text(to)}, WHAT)

    def _launch(self, tool: Any, asked: BeatRequest, turn: Optional[str], to: Listener) -> Any:
        """Готового нет: поётся в фоне и встаёт на деку само, если на ней за это время ничего не поменяли."""
        maker = self._loops if asked.reader else self._numbers
        why = maker.refusal()
        if why:
            return declined(refusal_text(why))
        piece = self._loop(0) if asked.reader else self._number(asked.style or self._any_style(), asked.seconds)
        deck = OpenDeck(tool, self._play)
        order = tool._owner.coming.begin(piece.title, deck, to.sent)  # noqa: SLF001 — дека заказа
        length = {"seconds": asked.seconds or READER_S} if asked.reader else {}
        if not maker.launch(piece.title, lambda: piece, turn, lambda made: self._done(made, order, to, length)):
            order.fail()
            return declined(STILL_TEXT)
        return tool_result({"ok": True, "pending": KIND, "source_message": SOON_TEXT + file_text(to)}, WHAT)

    def _done(self, made: ChoirTrack, order: ComingOrder, to: Listener, length: Mapping[str, float]) -> None:
        if made.reason:
            if order.fail() or (to.chat and not order.needless):
                self._tell(to, refusal_text(made.reason))
            return
        self._send_file(to, made.track_id, made.title)
        if not order.deliver(made.track_id, made.title, **length):
            self._log().info(f"🎤 [beatbox] {made.track_id} «{made.title}» готов, его уже не ждут: лежит на полке")
        self.stock()

    # ── подложка рэпа ──
    def stage(self) -> Dict[str, Any]:
        """Петля под рэп для ``BackingDeck``: собрана, но не запущена; петли нет — отказ, а она пока поётся."""
        row = next(iter(self._loops.shelf()), None)
        if row is None:
            self.stock()
            return {"ok": False, "reason": "not_ready", "detail": "петля битбокса ещё не спета"}
        library, track_id = self._library(), str(row["id"])
        try:
            track = audio_track(library.get_track_info(track_id), f"beatbox_{track_id[:8]}_{int(time.time())}")
        except AudioUnavailable as exc:
            return {"ok": False, "reason": exc.reason, "detail": exc.detail}
        library.increment_play_count(track_id)  # следующему рэпу — другая
        return {"program": render_audio(track, "A", once=False), "title": str(row.get("title") or ""),
                "source": "generated", "bpm": track.bpm_nominal}

    # ── полка ──
    def warm(self, after_s: float) -> None:
        """Спеть недостающее через ``after_s`` секунд после запуска: сразу робот занят собой."""
        timer = threading.Timer(after_s, self.stock)
        timer.daemon = True
        timer.start()

    def stock(self) -> None:
        """Полка впрок, по одной записи: две петли под рэп и по неигранному номеру каждого стиля. Не вышло — до
        следующей просьбы: повторять по кругу незачем."""
        maker, piece = self._wanted()
        if piece is None or maker.refusal():
            return
        maker.launch(piece.title, lambda: piece, None, lambda made: None if made.reason else self.stock())

    def _wanted(self) -> Tuple[ChoirMaker, Optional[BeatPiece]]:
        """Чего на полке не хватает."""
        ready = {str(row.get("request_key")) for row in self._loops.shelf()}
        for seed in range(len(LOOP_SEEDS)):
            if self._loop(seed).request_key not in ready:
                return self._loops, self._loop(seed)
        shelf = self._numbers.shelf()
        self._trim(shelf)
        fresh = {tag for row in shelf if not row.get("last_played_at") for tag in row["tags"]}
        style = next((style for style in TITLES if style not in fresh), "")
        return self._numbers, self._number(style, None) if style else None

    def _trim(self, shelf: Sequence[Mapping[str, Any]]) -> None:
        """Лишние номера — с диска: игранные давно и без оценки человека."""
        played = [row for row in shelf if row.get("last_played_at") and not int(row.get("rating") or 0) > 0]
        for row in played[:max(0, len(shelf) - KEPT)]:
            self._library().delete_track(str(row["id"]))

    def _any_style(self) -> str:
        return self._chance.choice(list(TITLES))

    def _number(self, style: str, seconds: Optional[float]) -> BeatPiece:
        return BeatPiece(style, self._chance.randrange(1, 1_000_000), seconds)

    @staticmethod
    def _loop(number: int) -> BeatPiece:
        return BeatPiece(LOOP_STYLE, LOOP_SEEDS[number], loop=True)

    # ── реплики и файл ──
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
        except Exception as exc:  # noqa: BLE001 — реплика и файл не роняют поток с записью
            self._log().warning(f"⚠️ [beatbox] {failed}: {type(exc).__name__}: {exc}")


__all__: List[str] = ["BeatRequest", "BeatboxOrder", "beat_request"]
