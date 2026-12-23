"""Живой сет (rob_box_project#6949 Ж3): трек сета меняет вариацию на каждой фразе — как лайвкодер правит код.

Слово владельца 22.12: «хотел бы, чтобы робот мог лайвкодить как диджей». Трек сета звучит своей формой, а каждые
:data:`LIVE_PHRASE_BARS` тактов от старта формы его программа заменяется вариацией того же трека
(``compose(..., variation=k)`` ядра ≥ 0.7.228: рисунки и синты баса и пэда, кит, слои сэмплов — новые; форма, темп,
тональность, хук, гармония, лид и бочка — те же). Замена — та же правка на ходу, что «бас громче»
(``RenardoAdapter.retune``, #4029): плееры меняют атрибуты на границе такта, трек не перезапускается, ``started`` не
публикуется, сетка и дуга громкости формы прежние.

Дирижёр не встраивается в ``SetSession`` и ``PlayerOwner``: он оборачивает источник треков сета (:meth:`source` —
помнит трек синтезом, его номер и деку) и пометку ``on_track_started`` (:meth:`started` — расписывает смены), а клок и
правку берёт у адаптера деки напрямую (``at``, ``check``, ``retune``). Играет ли ещё трек — ``owner.position``.

Вариация собирается в фоне за :data:`LIVE_PREPARE_BARS` тактов до своей границы; правка ставится за
:data:`LIVE_AHEAD_BEATS` доли до неё — ближайший такт и есть граница фразы. Не собралась, слоты деки не те, опоздала
к границе, отвергнута адаптером или трек уже не играет — фраза звучит как была (строка в логе, звук не трогаем).
Колбэки клока — под ``try``: сбой дирижёра пишется в лог и не роняет очередь клока, музыка играет дальше. Код
правки компилируется в фоне сборки (``renardo_adapter.compiled``): в потоке клока остаётся только ``exec``.

Ж4 (показ кода): в лог — карточка кода трека до первой смены (``🎛️ [live] … код: d1 >> play("x...") | …``) и на
каждой смене только переписанные строки (``live_code.changed_lines``), как правка лайвкодера.
Последние :data:`LIVE_TAIL_BARS` тактов формы — без смен: там аутро и блэнд со следующим треком. Смены — только в
первом проходе формы: продление прохода играет последнюю вариацию.

Ж5: человек правит трек словами («добавь баса», «убери барабаны», #4029, ``track_edit``) — трек живёт дальше: правится
та вариация, что звучит (:meth:`LiveConductor.hold`), следующие собираются по поправленному рецепту — у заказа и у сета
(``RecipeBook.variant``). Вариация, собранная до правки, не встаёт — вернула бы прежний звук; эта фраза звучит как
поправлена. «Развивай» — следующая вариация не на границе фразы, а сейчас: дальше номера идут от неё.

Ж2 (ядро ≥ 0.7.229): с дирижёром тема живёт :data:`LIVE_THEME_S` секунд — живая форма ``compose(live_s=…)``, середина
формы проходами (:func:`live_theme_s`); без дирижёра (нет деки Renardo) — клубная форма как есть: пять минут одного
рисунка без смен — хуже, чем одна-две минуты.
"""

from __future__ import annotations

import logging
import threading
from collections import deque
from contextlib import contextmanager
from dataclasses import replace
from typing import Any, Callable, Deque, Dict, Iterator, List, Mapping, Optional, Sequence, Tuple

from rob_box_dialog_host.music_player_state import build_music_code_payload
from rob_box_music.model import BEATS_PER_BAR, Track
from rob_box_music.render.renardo import at_form_start

from .live_code import bar_at, changed_lines, code_lines, section_at
from .renardo_adapter import compiled

_LOG = logging.getLogger(__name__)

#: Тактов на вариацию: фраза диджея (16 тактов — ~29 с при 132 BPM). 0 — живой сет выключен.
LIVE_PHRASE_BARS = 16
#: За сколько тактов до границы фразы собирать вариацию (компоновка и рендер на Sound Pi — секунды).
LIVE_PREPARE_BARS = 4
#: Последние такты формы без смен вариации: аутро и блэнд со следующим треком (блэнд — до 8 тактов).
LIVE_TAIL_BARS = 16
#: За сколько долей до границы фразы ставить правку: ``retune`` берёт ближайшую границу такта.
LIVE_AHEAD_BEATS = 1.0
#: Сколько последних вставших смен помнить (``applied``: «что играет» и проверки).
LIVE_APPLIED_KEPT = 32
#: Сколько секунд живёт одна тема живого сета (#6949 Ж2): запись 5 мин владельцу понравилась (ТГ 22.12 16:3xZ).
LIVE_THEME_S = 300.0

#: Вариация ``variation`` трека ``track_id`` → модель трека (``recipe.RecipeBook.variant``: по его рецепту).
Variant = Callable[[str, int], Any]
#: Трек и дека → программа деки (``session.deck_program``).
ProgramOf = Callable[[Any, str], Any]
#: Источник трека сета ``(номер, дека) → трек`` (``session.TrackSource``).
Source = Callable[[int, str], Any]
#: Что звучит у живого трека: номер вариации и строки её программы (по строке на плеер).
Sounding = Tuple[int, Tuple[str, ...]]


class LiveOrder:
    """Живой свой синт-трек заказа (``request_music``, «включи клубняк», #6949): дирижёр по рецепту редактора
    (``recipe.RecipeBook.variant``) — вариации каждые 16 тактов по кругу формы; новый заказ — прошлый дирижёр
    без смен. ``dj`` — ``DjSetTool`` (дека ``adapter`` и ``publish_code`` ставит ``mcp_server``)."""

    def __init__(self, owner: Any, dj: Any, program_of: ProgramOf, logger: Any = None) -> None:
        self._owner, self._dj, self._program_of, self._log = owner, dj, program_of, logger or _LOG
        self.conductor: Optional[LiveConductor] = None

    def stop(self) -> None:
        if self.conductor is not None:
            self.conductor.stop()
        self.conductor = None

    def start(self, track_id: str, model: Any, editor: Any) -> bool:
        """Трек ``track_id`` (модель ``model``) уже играет: расписать смены. Рецепт вариация берёт у редактора
        ``editor`` (``track_edit.TrackEditor``) к своей сборке — правка человека в нём уже есть. ``False`` — без смен
        (нет рецепта, деки Renardo или трек не играет)."""
        self.stop()
        recipes = editor.recipes
        recipe = recipes.get(track_id)
        if recipe is None:
            return False
        conductor = LiveConductor(self._owner, getattr(self._dj, "adapter", None), recipes.variant, self._program_of,
                                  logger=self._log, publish=getattr(self._dj, "publish_code", None),
                                  set_id=recipe.plan.set_id)
        if conductor.play_loop(track_id, recipe.track_no, recipe.deck, model):
            self.conductor = editor.live = conductor
        return self.conductor is not None


def live_theme_s(adapter: Any, phrase_bars: int = LIVE_PHRASE_BARS) -> float:
    """Длина темы сета, секунд, для ``session.plan_source(live_s=…)``: есть дека Renardo для смен вариаций —
    :data:`LIVE_THEME_S`, нет — 0 (клубная форма как есть)."""
    return LIVE_THEME_S if adapter is not None and phrase_bars > 0 else 0.0


def _start_thread(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, name="rbx-live-variant", daemon=True).start()


def _statement_key(line: str) -> str:
    """Чему присваивает строка программы: плеер (``p1 >> …`` → ``p1``), атрибут (``c1.buf = …`` → ``c1.buf``)."""
    if " >> " in line:
        return line.split(" >> ", 1)[0]
    return line.split(" = ", 1)[0] if " = " in line else line


def _players(lines: Sequence[str]) -> Dict[str, str]:
    """Строки программы Renardo по тому, чему они присваивают, в порядке программы: ``{"c1.buf": …, "c1": "c1 >> …"}``
    (комментарии и пустые — мимо)."""
    return {_statement_key(line): line for line in lines if line.strip() and not line.startswith("#")}


def changed_players(playing: Sequence[str], program: Any) -> Any:
    """Программа правки: только плееры, чья строка отличается от звучащей (``playing``). Правка живой формы целиком —
    сотни миллисекунд ``exec`` в потоке клока (списки нот на 160+ тактов); лид и бочка вариации те же, их строки
    исполнять незачем: плеер с той же строкой звучит как звучал."""
    now, new = _players(playing), _players(program.code.splitlines())
    changed = {name for name, line in new.items() if now.get(name) != line}
    changed |= {name.split(".", 1)[0] for name in changed if "." in name}  # новые ``c1.buf`` — и строку ``c1 >> …``
    return replace(program, code="".join(f"{line}\n" for name, line in new.items() if name in changed))


def _merged(playing: Sequence[str], program: Any) -> Tuple[str, ...]:
    """Строки, которые звучат после правки ``program`` поверх ``playing``."""
    players = _players(playing)
    players.update(_players(program.code.splitlines()))
    return tuple(players.values())


def phrase_starts(start_beat: float, form_beats: float, phrase_bars: int = LIVE_PHRASE_BARS,
                  tail_bars: int = LIVE_TAIL_BARS) -> List[float]:
    """Доли клока, с которых звучит очередная вариация первого прохода формы: каждые ``phrase_bars`` тактов от старта,
    пока до конца формы остаётся не меньше ``tail_bars`` тактов. Выключено (``phrase_bars`` 0) — пусто."""
    if phrase_bars <= 0:
        return []
    phrase, last = phrase_bars * BEATS_PER_BAR, start_beat + form_beats - tail_bars * BEATS_PER_BAR
    out, beat = [], start_beat + phrase
    while beat <= last + 1e-9:
        out.append(beat)
        beat += phrase
    return out


class _Played:
    """Трек синтезом, отданный сету: номер, дека, модель; слоты его программы и карточка кода того, что звучит
    (``live_code``, Ж4) — лениво (рендер — в фоне)."""

    def __init__(self, track_no: int, deck: str, track: Any) -> None:
        self.track_no, self.deck, self.track = track_no, deck, track
        self.slots: Optional[Dict[str, str]] = None
        self.code: Tuple[str, ...] = ()
        #: Строки программы Renardo, которая сейчас звучит (по строке на плеер): правка исполняет только изменённые.
        self.lines: Tuple[str, ...] = ()
        #: Какая вариация звучит (0 — трек, как собран); правки человека (Ж5): сколько встало, не идёт ли сейчас и на
        #: сколько вариаций его «развивай» опередило расписание фраз.
        self.variation = 0
        self.edits = 0
        self.held = False
        self.ahead = 0

    def outdated(self, edits: int) -> bool:
        """Вариация, собранная при ``edits`` правках человека, вернула бы прежний звук: он правит трек сейчас или уже
        поправил."""
        return self.held or self.edits != edits


class LiveConductor:
    """Смены вариаций играющего трека сета.

    ``owner`` — :class:`PlayerOwner` (``position``: играет ли трек, доля старта и форма); ``adapter`` —
    ``RenardoAdapter`` (``at``, ``check``, ``retune``; ``None`` — живого сета нет); ``variant`` — :data:`Variant`
    (``None`` — нет); ``program_of`` — :data:`ProgramOf`; ``submit`` — где собирать вариацию (фоновый поток: клок не
    ждёт рендера). Выключенный дирижёр (:attr:`enabled` ложно) отдаёт обёртки как есть — сет звучит, как собран.
    """

    def __init__(self, owner: Any, adapter: Any, variant: Optional[Variant], program_of: ProgramOf, *,
                 phrase_bars: int = LIVE_PHRASE_BARS, prepare_bars: int = LIVE_PREPARE_BARS,
                 tail_bars: int = LIVE_TAIL_BARS, submit: Optional[Callable[[Callable[[], None]], None]] = None,
                 logger: Any = None, publish: Optional[Callable[[str], None]] = None,
                 set_id: Optional[str] = None) -> None:
        self._owner = owner
        #: Тело ``/voice/music/code`` (Ж4: мостик и шлем) — карточка трека и каждая смена; ``None`` — только журнал.
        self._publish = publish
        self._set_id = set_id
        self._adapter = adapter
        self._variant = variant
        self._program_of = program_of
        self._phrase_bars = int(phrase_bars)
        self._prepare = float(prepare_bars * BEATS_PER_BAR)
        self._tail_bars = int(tail_bars)
        self._submit = submit or _start_thread  # фоновый поток (тесты подменяют ``_start_thread`` модуля)
        self._log = logger or _LOG
        self._lock = threading.Lock()
        self._generation = 0
        self._played: Dict[str, _Played] = {}  # track_id → трек синтезом, отданный сету (играет или следующий)
        #: Смены, вставшие на такт: ``track_id``, ``variation``, ``at_beat``.
        self.applied: Deque[Dict[str, Any]] = deque(maxlen=LIVE_APPLIED_KEPT)

    @property
    def enabled(self) -> bool:
        return self._adapter is not None and self._variant is not None and self._phrase_bars > 0

    def source(self, fn: Source) -> Source:
        """Источник треков сета, который запоминает трек синтезом (номер и деку) для смен вариаций."""
        if not self.enabled:
            return fn

        def next_track(track_no: int, deck: str) -> Any:
            track = fn(track_no, deck)
            if isinstance(track, Track):  # файл генерации и готовая программа вариаций не имеют
                with self._lock:
                    self._played[track.track_id] = _Played(track_no, deck, track)
            return track

        return next_track

    def started(self, note: Callable[[str], str]) -> Callable[[str], str]:
        """Пометка ``on_track_started`` сета, которая ещё и расписывает смены вариаций вставшего трека."""
        if not self.enabled:
            return note

        def on_started(track_id: str) -> str:
            try:
                self._track_started(track_id)
            except Exception as exc:  # noqa: BLE001 — поток клока: сбой дирижёра не роняет сет
                self._log.warning(f"⚠️ [live] {track_id} смены не расписаны: {type(exc).__name__}: {exc}")
            return note(track_id)

        return on_started

    def stop(self) -> None:
        """Новый заказ: смены прошлого трека устаревают."""
        with self._lock:
            self._generation += 1
            self._played = {}
        self._log.info("🎛️ [live] смены вариаций остановлены — новый заказ")

    @contextmanager
    def hold(self, track_id: str) -> Iterator[Optional[Sounding]]:
        """Человек правит трек (``track_edit.TrackEditor``): :data:`Sounding` — какую вариацию править, ``None`` — трек
        не живой. Пока правка идёт, вариации не встают."""
        with self._lock:
            played = self._played.get(track_id)
        if played is None:
            yield None
            return
        played.held = True
        try:
            self._base_slots(track_id, played)
            with self._lock:
                sounding = played.variation, played.lines
            yield sounding
        finally:
            played.held = False

    def edited(self, track_id: str, variation: int, made: Tuple[Any, Any], info: Mapping[str, Any]) -> None:
        """Поток клока: правка человека встала на такт — звучит вариация ``variation`` (та же или, по «развивай»,
        следующая); ``made`` — её трек и программа переписанных плееров. Звать после правки рецепта: вариация, собранная
        раньше, теперь устарела."""
        with self._lock:
            played = self._played.get(track_id)
            if played is None:
                return
            played.edits += 1
            played.ahead += variation - played.variation
            played.variation = variation
        self._guarded(track_id, lambda: self._landed(track_id, played, "правка", made, info))

    def play_loop(self, track_id: str, track_no: int, deck: str, track: Any) -> int:
        """Свой синт-трек заказа («включи клубняк», ``request_music``): его форма повторяется до стопа — смены вариаций
        на каждой фразе каждого прохода, номера вариаций идут подряд. Звать после ``started`` (трек уже играет).
        Вернуть число смен первого прохода (0 — дирижёр выключен или трек не играет)."""
        if not self.enabled or not isinstance(track, Track):
            return 0
        with self._lock:
            self._played = {track_id: _Played(track_no, deck, track)}
        return self._track_started(track_id, loop=True)

    def _track_started(self, track_id: str, loop: bool = False) -> int:
        """Трек встал: расписать смены вариаций первого прохода (у трека синтезом); ``loop`` — и следующих проходов
        (одиночный трек играет форму по кругу). Вернуть число смен первого прохода."""
        with self._lock:
            self._generation += 1
            generation = self._generation
            played = self._played.get(track_id)
            if played is not None:  # сыгранные — забыть; следующий (уже собранный заранее) — оставить
                self._played = {k: v for k, v in self._played.items() if v.track_no >= played.track_no}
        where = self._owner.position(track_id)
        if played is None or where is None:
            return 0
        count = self._schedule_pass(generation, track_id, played, (where[1], where[2]), 1, loop)
        if count:
            self._log.info(f"🎛️ [live] {track_id} вариаций за проход: {count}, фраза {self._phrase_bars} тактов"
                           f"{', по кругу формы' if loop else ''}")
        # карточка кода трека — сразу (мостик видит, что звучит), рендер базы — в фоне, не в клоке
        self._submit(lambda: self._guarded(track_id, lambda: self._base_slots(track_id, played)))
        return count

    def _schedule_pass(self, generation: int, track_id: str, played: _Played, form: Tuple[float, float], first: int,
                       loop: bool) -> int:
        """Смены одного прохода формы ``form`` = (доля старта, долей): вариации ``first…``; у трека по кругу — без
        хвоста без смен (сведения нет), граница следующего прохода — тоже смена, на ней же — расписание следующего."""
        start, beats = form
        starts = phrase_starts(start, beats, self._phrase_bars, 0 if loop else self._tail_bars)
        for variation, boundary in enumerate(starts, start=first):
            self._at(boundary - self._prepare, track_id, generation,
                     lambda b=boundary, k=variation: self._submit(
                         lambda: self._guarded(track_id, lambda: self._build(generation, track_id, played, b, k))))
        if loop and starts:
            self._at(start + beats, track_id, generation, lambda: self._schedule_pass(
                generation, track_id, played, (start + beats, beats), first + len(starts), loop))
        return len(starts)

    def _playing(self, track_id: str, generation: int) -> bool:
        with self._lock:
            if generation != self._generation:
                return False
        return self._owner.position(track_id) is not None

    def _guarded(self, track_id: str, fn: Callable[[], None]) -> None:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001 — поток клока или сборки: фраза звучит как была
            self._log.warning(f"⚠️ [live] {track_id} сбой дирижёра: {type(exc).__name__}: {exc} — фраза как была")

    def _at(self, beat: float, track_id: str, generation: int, fn: Callable[[], None]) -> None:
        """``fn`` из потока клока на доле ``beat``, если трек ещё играет и не встал следующий; сбой — в лог."""
        def tick() -> None:
            if self._playing(track_id, generation):
                self._guarded(track_id, fn)

        self._adapter.at(float(beat), tick)

    def _base_slots(self, track_id: str, played: _Played) -> Dict[str, str]:
        """Слоты программы трека; в первый раз — и карточка его кода в лог и на ``/voice/music/code`` (что звучит до
        первой смены). Зовётся из фона: на старте трека и при сборке первой вариации — кто раньше."""
        if played.slots is not None:
            return played.slots
        program = self._program_of(played.track, played.deck)
        code = code_lines(played.track, dict(program.slots))
        with self._lock:
            first = played.slots is None
            if first:
                played.slots, played.lines = dict(program.slots), tuple(program.code.splitlines())
                played.code = code
        if first:
            self._log.info(f"🎛️ [live] {track_id} код: " + " | ".join(code))
            self._send(track_id, code, (), section_at(played.track, 0))
        return played.slots  # type: ignore[return-value]

    def _send(self, track_id: str, code: Tuple[str, ...], changed: Tuple[int, ...], section: Optional[str]) -> None:
        if self._publish is not None:
            self._publish(build_music_code_payload(track_id, code, changed, set_id=self._set_id, section=section))

    def _yields(self, track_id: str, played: _Played, variation: int, edits: int) -> bool:
        """Вариация, собранная при ``edits`` правках, уступает правке человека (:meth:`_Played.outdated`)."""
        outdated = played.outdated(edits)
        if outdated:
            self._log.info(f"🎛️ [live] {track_id} вариация {variation} уступила правке — фраза как была")
        return outdated

    def _build(self, generation: int, track_id: str, played: _Played, boundary: float, variation: int) -> None:
        """Фон: собрать вариацию (``variation`` — номер по расписанию) и поставить правку за долю до границы фразы."""
        edits = played.edits  # до сборки: правка человека, вставшая во время неё, делает вариацию устаревшей
        variation += played.ahead
        if not self._playing(track_id, generation) or self._yields(track_id, played, variation, edits):
            return
        try:
            track = self._variant(track_id, variation)
            program = self._program_of(track, played.deck)
        except Exception as exc:  # noqa: BLE001 — фраза звучит как была
            self._log.warning(f"⚠️ [live] {track_id} вариация {variation} не собрана: {type(exc).__name__}: {exc}")
            return
        slots = self._base_slots(track_id, played)
        if dict(program.slots) != slots:
            self._log.warning(f"⚠️ [live] {track_id} вариация {variation}: слоты деки другие "
                              f"({sorted(program.slots)} ≠ {sorted(slots)}) — фраза как была")
            return
        problem = self._adapter.check(program)  # буферы новых сэмплов вариации — здесь, в фоне, а не в клоке
        if problem is not None:
            self._log.warning(f"⚠️ [live] {track_id} вариация {variation} отвергнута {problem[0]}: {problem[1]} "
                              f"— фраза как была")
            return
        where = self._owner.position(track_id)
        if where is None or not self._playing(track_id, generation):
            return
        base, edit = played.lines, changed_players(played.lines, program)
        for prepared in (program, edit):  # код правки (как у ``retune``) — в фоне, не в клоке
            compiled(at_form_start(prepared.code, where[1]))
        now = self._adapter.beat_now()  # доля клока после сборки, проверки и компиляции
        if now > boundary - LIVE_AHEAD_BEATS:
            self._log.warning(f"⚠️ [live] {track_id} вариация {variation} опоздала к доле {boundary:g} "
                              f"(сейчас {now:.2f}) — фраза как была")
            return
        self._at(boundary - LIVE_AHEAD_BEATS, track_id, generation,
                 lambda: self._apply(track_id, played, (where[1], boundary),
                                     (variation, edits, edit if played.lines is base else program, track)))

    def _apply(self, track_id: str, played: _Played, beats: Tuple[float, float],
               change: Tuple[int, int, Any, Any]) -> None:
        """Поток клока: вариация — в слоты играющей деки на ближайшей границе такта (это граница фразы). ``beats`` —
        доля старта формы и граница фразы; ``change`` — номер вариации, при скольких правках человека она собрана, её
        программа и трек. Проверка ресурсов (загрузка буферов) и компиляция — уже в фоне (:meth:`_build`): здесь только
        ``retune``."""
        (start_beat, boundary), (variation, edits, program, track) = beats, change

        def wanted() -> bool:  # правка человека могла начаться и между этой долей и границей фразы
            return self._owner.position(track_id) is not None and not self._yields(track_id, played, variation, edits)

        def on_done(info: Dict[str, Any]) -> None:
            if not info.get("ok"):
                self._log.warning(f"⚠️ [live] {track_id} вариация {variation} не встала: {info}")
                return
            with self._lock:
                self.applied.append({"track_id": track_id, "variation": variation, "at_beat": info.get("at_beat")})
                played.variation = variation
            self._landed(track_id, played, f"вариация {variation}", (track, program), info)

        if not wanted():
            return
        at = self._adapter.retune(program, start_beat, None, wanted,
                                  lambda info: self._guarded(track_id, lambda: on_done(info)))
        if abs(float(at) - boundary) > 1e-6:
            self._log.warning(f"⚠️ [live] {track_id} вариация {variation} встаёт на долю {at:g}, а не {boundary:g}")

    def _landed(self, track_id: str, played: _Played, what: str, made: Tuple[Any, Any],
                info: Mapping[str, Any]) -> None:
        """Поток клока: ``what`` (вариация или правка человека) встала на такт. ``made`` — трек, что звучит теперь, и
        программа переписанных плееров: она — в звучащие строки, карточка кода с изменённым — в лог и на мостик."""
        track, program = made
        code = code_lines(track, played.slots)
        with self._lock:
            edits, played.code = changed_lines(played.code, code), code
            played.lines = _merged(played.lines, program)
        self._log.info(f"🎛️ [live] {track_id} {what} встала на долю {info.get('at_beat')} "
                       f"(клок после exec {info.get('clock_beat')}): " + (" | ".join(edits) or "код тот же"))
        where = self._owner.position(track_id)
        if where is None:
            return
        section = section_at(track, bar_at(track, float(info["at_beat"]), where[1]))
        self._send(track_id, code, tuple(i for i, line in enumerate(code) if line in edits), section)


__all__ = ["LIVE_AHEAD_BEATS", "LIVE_APPLIED_KEPT", "LIVE_PHRASE_BARS", "LIVE_PREPARE_BARS", "LIVE_TAIL_BARS",
           "LIVE_THEME_S", "LiveConductor", "LiveOrder", "ProgramOf", "Sounding", "Source", "Variant",
           "changed_players", "live_theme_s", "phrase_starts"]
