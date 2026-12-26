"""Библиотека партитур на устройстве (ADR-0154 §3.2, §3.5; PR-5): индекс ``score_index`` и JSON ``ScoreMaterial``.

Каталог библиотеки — один, самодостаточный: ``score_index.db`` (таблица ``score_index``, пишет офлайн-импортёр
``scripts/music/score_import.py --db <каталог>/score_index.db``) и JSON-материалы рядом (``--out-dir <каталог>``,
имя файла — колонка ``file``). Путь — :data:`ENV` или :data:`DEFAULT_DIR`: ресурсный пак на хосте, как сэмплы
(решение Шифу по В7, 07.10: вариант «б»), bind-mount в контейнер голоса тем же путём, ``:ro``. Сам пак (запись
манифеста и фетчер) — отдельный PR.

Поиск (#3512): тема разрешается в строки поиска ОДИН раз — ``search.part_query`` (семена и связи реестра, алиасы,
слова архива по звуку, жанр); мелодии RTTTL и партитуры ищутся по одним строкам (``ThemeHits.query``).
:class:`ScoreIndex` — словарный индекс по звуковым ключам слов названия и композитора и по жанрам PDMX, строится
один раз (в фоне при старте ноды): запрос — пересечение списков, без прохода по всем строкам (M7 ≤ 100 мс при
135 тыс. партитур).

Нет каталога, индекса или таблицы — :meth:`ScoreLibrary.rows` пуст, а :attr:`ScoreLibrary.state` — честная строка
причины для лога: сет играет хуки RTTTL, как до PR-5. Битый JSON или материал, не прошедший валидатор, — пропуск с
причиной (:meth:`ScoreLibrary.load`), не падение сета. В git партитур и библиотеки нет (ADR-0154 В1, ADR-0155 В1).
"""

from __future__ import annotations

import bisect
import heapq
import os
import pathlib
import re
import sqlite3
import threading
import time
from collections import Counter
from functools import lru_cache
from typing import Any, Dict, List, Mapping, Optional, Sequence, Set, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.choice import score
from rob_box_music.material import MaterialError, ScoreMaterial, from_json
from rob_box_music.rtttl import THEME_HOOKS
from rob_box_music.set_plan import seeded_plan
from rob_box_music.sound_ask import SoundAsk
from rob_box_music.works import (SCORE, WorkCandidate, WorkRef, WorkWord, form_beats, known_work, long_form,
                                 meter_fit)

from ..core.translit_ru import transliterate_ru
from .search import (_PREFIX_SLACK, _WHOLE_WORD_MAX, PartQuery, Term, ThemeQuery, round_robin, sound_key,
                     title_key)
from .work_parts import by_fame

#: Переменная окружения с каталогом библиотеки (перекрывает :data:`DEFAULT_DIR`).
ENV = "ROB_BOX_SCORE_LIBRARY"
#: Ресурсный пак на хосте (В7 «б»), рядом с ``/opt/rob_box/samples`` и ``/opt/rob_box/models``.
DEFAULT_DIR = "/opt/rob_box/scores"
INDEX_FILE = "score_index.db"
#: Столько партитур помнит библиотека: одна занимает ~0,3 МБ (замер на Pi 24.12), заказ пьесы читает до восьми.
KEPT_SCORES = 64
_COLUMNS = ("material_id", "title", "composer", "genres", "rating", "n_ratings", "n_views", "bars", "meter", "file")
#: Язык слов, которые хор споёт (#5542): столбец есть с пака 2026.12.26.2, в прежних слов никто не знает.
_WORDS = "words"
#: Поля словарного индекса: слова названия и слова композитора — раздельно.
TITLE, COMPOSER = "title", "composer"
_CYR_RE = re.compile(r"[а-яё]", re.IGNORECASE)
#: Звуковые ключи известных композиторов (``knowledge.COMPOSER_RU``). Решая, композитор ли слово заказа
#: (:meth:`ScoreIndex.composer_role`), поле «композитор» совпадает с ним началом слова (падеж: «чайковского» →
#: «tchaikovsky») только у них; у прочих — только целым словом. Живой робот 21.12 (#6831): «сыграй горного короля
#: Грига» — «короля» (``korol``) началом совпало с «Alex Koroli», стало композитором, и жёсткий фильтр композитора
#: (#3604) сыграл «CyÐep гyÐ» вместо Грига.
_KNOWN_COMPOSER_KEYS = frozenset(sound_key(word) for name in kn.COMPOSER_RU for word in title_key(name).split())


def _keys(text: str, memo: Dict[str, str]) -> Set[str]:
    """Звуковые ключи слов текста (русские буквы — транслитом): «J. S. Bach» → {j, s, ba4}; ``memo`` — ключ слова
    считается один раз на постройку индекса (слова названий повторяются).

    Нижний регистр — до транслита: карта ``transliterate_ru`` знает только строчные, а ``title_key`` режет слово
    по ``[a-z0-9а-я]``. «Лунная» без ``.lower()`` становится «Лunnaya», и «я» выпадает из ключа — заглавное
    русское название не находится само по себе.
    """
    text = str(text or "").lower()
    out = set()
    for word in title_key(transliterate_ru(text) if _CYR_RE.search(text) else text).split():
        key = memo.get(word)
        if key is None:
            key = memo[word] = sound_key(word)
        out.add(key)
    return out


class ScoreIndex:
    """Словарный индекс партитур: звуковой ключ слова названия/композитора → строки, жанр PDMX → строки.

    Строки пронумерованы в порядке ранга (рейтинг PDMX, число оценок, ``material_id``): меньший номер — выше, и
    отбор лучших — ``heapq.nsmallest`` по найденным номерам, без сортировки всего каталога."""

    def __init__(self, rows: Sequence[Mapping[str, Any]]) -> None:
        ranked = sorted(rows, key=lambda r: (-float(r.get("rating") or 0.0), -int(r.get("n_ratings") or 0),
                                             str(r["material_id"])))
        self.ids: Tuple[str, ...] = tuple(str(r["material_id"]) for r in ranked)
        self._rows = ranked  # название, композитор и рейтинг кандидата произведения (ADR-0157 §3.2)
        self._title_len: List[int] = []
        # поля раздельно (ADR-0157 §1.2 п.4): у кандидата произведения композитор — поле, а не слово названия
        self._fields: Dict[str, Dict[str, List[int]]] = {TITLE: {}, COMPOSER: {}}
        self._genres: Dict[str, List[int]] = {}
        memo: Dict[str, str] = {}
        for i, row in enumerate(ranked):
            title = _keys(row.get("title"), memo)
            self._title_len.append(len(title))
            for name, keys in ((TITLE, title), (COMPOSER, _keys(row.get("composer"), memo))):
                for key in keys:
                    self._fields[name].setdefault(key, []).append(i)
            for genre in str(row.get("genres") or "").lower().split("-"):
                if genre:
                    self._genres.setdefault(genre, []).append(i)
        self._sorted_keys = {name: sorted(words) for name, words in self._fields.items()}

    def _word(self, key: str, start: str = "", by_start: bool = False, fields: Sequence[str] = (TITLE, COMPOSER),
              known: Optional[frozenset] = None) -> Set[int]:
        """Строки со словом ``key`` (или ``start``) в полях ``fields``; ``by_start`` — и словом, начинающимся с
        ``start`` (падеж, «интерстеллара»), не длиннее на :data:`search._PREFIX_SLACK` букв; ``known`` — началом
        совпадают только эти слова поля (:data:`_KNOWN_COMPOSER_KEYS`)."""
        out: Set[int] = set()
        for name in fields:
            words, keys = self._fields[name], self._sorted_keys[name]
            out.update(words.get(key, ()), words.get(start, ()) if start else ())
            i = bisect.bisect_left(keys, start) if by_start and start else len(keys)
            while i < len(keys) and keys[i].startswith(start):
                if len(keys[i]) - len(start) <= _PREFIX_SLACK and (known is None or keys[i] in known):
                    out.update(words[keys[i]])
                i += 1
        return out

    def _phrase(self, text: str, fields: Sequence[str] = (TITLE, COMPOSER),
                known: Optional[frozenset] = None) -> Set[int]:
        """Строки, где есть все слова строки поиска; длинное слово (> :data:`search._WHOLE_WORD_MAX`) — и по
        началу, короткое — только целым («bach» ≠ «Bachelor»)."""
        keys = [sound_key(w) for w in title_key(text).split()]
        if not keys:
            return set()
        rows: Optional[Set[int]] = None
        for key, word in zip(keys, title_key(text).split()):
            hits = self._word(key, key, len(word) > _WHOLE_WORD_MAX, fields, known)
            rows = hits if rows is None else rows & hits
            if not rows:
                return set()
        return rows or set()

    def _spelled(self, word: WorkWord, field: str, known: Optional[frozenset] = None) -> Set[int]:
        """Строки, где в поле ``field`` есть слово заказа (любое написание, целым словом или началом; ``known`` —
        началом только эти слова поля)."""
        return set().union(*(self._phrase(s, (field,), known) for s in word.spellings))

    def composer_role(self, word: WorkWord) -> Optional[bool]:
        """Слово заказа — имя композитора: в поле «композитор» оно встречается чаще, чем в названиях («bach» —
        у тысяч партитур Баха, «toccata» — в названиях). Ни там ни там — ``None`` (решает каталог RTTTL). Поле
        «композитор» считается целым словом, началом — только у известных композиторов (:data:`_KNOWN_COMPOSER_KEYS`,
        #6831): «короля» — не «Koroli»."""
        composer = len(self._spelled(word, COMPOSER, _KNOWN_COMPOSER_KEYS))
        title = len(self._spelled(word, TITLE))
        return composer > title if composer or title else None

    def composer_core(self, words: Sequence[WorkWord]) -> Tuple[WorkWord, ...]:
        """Слова, которые вместе называют одного композитора (#3608): идут от самого частого в поле «композитор»,
        слово, после которого общих партитур нет, — не композитор (звучит как чья-то фамилия, «ебанем»), оно уходит
        в название. Иначе одно такое слово пустило бы композитора в «у автора ничего не нашлось»."""
        rows: Optional[Set[int]] = None
        kept: List[WorkWord] = []
        by_support = sorted(words, key=lambda w: -len(self._spelled(w, COMPOSER)))
        for word in by_support:
            found = self._spelled(word, COMPOSER)
            joint = found if rows is None else rows & found
            if joint:
                rows, kept = joint, [*kept, word]
        return tuple(w for w in words if w in kept)

    def work_candidates(self, ref: WorkRef, limit: int = kn.WORK_SCORE_CANDIDATES,
                        hooks: Sequence[frozenset] = (), sung: bool = False) -> List[WorkCandidate]:
        """Партитуры произведения (ADR-0157 §3.2): композитор назван — только с ним в поле ``composer``; слова
        названия — в поле ``title``, целым словом. Названы оба — сначала произведение, затем другие пьесы того же
        композитора (ближайшее). ``sung`` — только те, у которых хор споёт слова (#5542). Лучшие ``limit`` — по
        признакам выбора (``choice.score``: название, рейтинг, узнаваемость по ``hooks`` — словам RTTTL-хуков заказа
        (``works.hook_words``) и просмотрам, длинная форма; части одного произведения — по известности,
        :func:`.work_parts.by_fame`), без сортировки всего."""
        rows, match = _asked(self, ref, sung)
        cands = by_fame({i: self._candidate(i, match.get(i, 0.0), 1.0 if ref.composer else 0.0, hooks) for i in rows})
        best = heapq.nlargest(limit, rows, key=lambda i: (score(cands[i].features()), -i))
        return [cands[i] for i in best]

    def _candidate(self, i: int, title_match: float, composer_match: float,
                   hooks: Sequence[frozenset]) -> WorkCandidate:
        """Кандидат строки ``i`` с признаками выбора (размер играется песней, рейтинг PDMX 0..1, узнаваемость,
        длинная форма)."""
        row = self._rows[i]
        title = str(row.get("title") or "")
        return WorkCandidate(self.ids[i], SCORE, title, str(row.get("composer") or ""), title_match, composer_match,
                             meter_fit(row.get("meter")), min(1.0, float(row.get("rating") or 0.0) / 5.0),
                             known_work(row.get("n_views"), title, hooks),
                             long_form(form_beats(row.get("bars"), row.get("meter"))))

    def _term(self, term: Term) -> Set[int]:
        """Строки с любым написанием слова: строки поиска (семена, алиасы, слова архива) или само слово по звуку."""
        rows: Set[int] = set()
        for alt in term.alts:
            rows |= self._phrase(alt)
        word, word_stem, by_start = term.latin
        if word:
            rows |= self._word(sound_key(word), sound_key(word_stem), by_start)
        return rows

    def _words_of(self, terms: Sequence[Term]) -> Set[int]:
        """Строки, где есть все слова (пересечение, пустое — сразу)."""
        rows: Optional[Set[int]] = None
        for term in terms:
            hits = self._term(term)
            rows = hits if rows is None else rows & hits
            if not rows:
                return set()
        return rows or set()

    def _part(self, part: PartQuery) -> Tuple[Set[int], int]:
        """``(строки части, слов части для «название — ровно слова темы»)``: все значимые слова части или любая
        строка связи реестра; часть из одного жанра — партитуры жанра (:data:`knowledge.SCORE_GENRES`). Слово жанра
        в части со словами («кино про космос») — окно каталога, не слово названия."""
        if part.genre_only:
            rows = set().union(*(self._genres.get(g, ()) for g in kn.SCORE_GENRES.get(part.genre or "", ())))
            return rows, 0
        content = [t for t in part.terms if not part.genre or not _genre_word(t.word)]
        rows = self._words_of(content) if content else set()
        for query in part.links:
            rows |= self._phrase(query)
        return rows, len(content)

    def search(self, query: Optional[ThemeQuery], limit: int = THEME_HOOKS) -> Tuple[str, ...]:
        """Материалы темы: по частям (лучшие первыми: название ровно из слов части, затем ранг), слияние по кругу —
        «Бах и Моцарт» чередует Баха и Моцарта."""
        lists = []
        for part in (query.parts if query else ()):
            rows, n_words = self._part(part)
            # «название — ровно слова части» только у части со словами: у жанра (0 слов) первыми встали бы
            # названия без единого читаемого слова (кракозябры PDMX, 07.10)
            best = heapq.nsmallest(limit, rows, key=lambda i: (bool(n_words) and self._title_len[i] != n_words, i))
            lists.append([self.ids[i] for i in best])
        return tuple(round_robin(lists, limit))


def _asked(index: ScoreIndex, ref: WorkRef, sung: bool) -> Tuple[Set[int], Dict[int, float]]:
    """Строки заказа и насколько их названия совпали с ним; ``sung`` — только строки со словами, которые хор споёт."""
    composer = _all_of([index._spelled(w, COMPOSER) for w in ref.composer])
    words = [index._spelled(w, TITLE) for w in ref.title]
    title = _all_of(words) or set()
    rows = composer if composer is not None else title  # композитор назван — только его партитуры
    rows = {i for i in rows if index._rows[i].get(_WORDS)} if sung else rows
    match = {i: ref.title_match(str(index._rows[i].get("title") or ""), len(ref.title)) for i in title & rows}
    if composer is not None and not match:  # название не совпало целиком (слова просьбы, опечатка): по словам
        found = Counter(i for hit in words for i in hit & rows)
        match = {i: ref.title_match(str(index._rows[i].get("title") or ""), n) for i, n in found.items()}
    return rows, match


def _all_of(sets: Sequence[Set[int]]) -> Optional[Set[int]]:
    """Пересечение (все слова); слов нет — ``None`` (слот пуст, а не «ничего не нашлось»)."""
    return set.intersection(*sets) if sets else None


def _genre_word(word: str) -> bool:
    """Слово жанра или слово при жанре («кино», «классической», «музыки»)."""
    return word in kn.GENRE_FILLER or any(word.startswith(key) for key in kn.GENRE_TAGS)


def library_dir() -> str:
    """Каталог библиотеки: :data:`ENV`, иначе :data:`DEFAULT_DIR`."""
    return os.environ.get(ENV, "").strip() or DEFAULT_DIR


class ScoreLibrary:
    """Индекс партитур читается один раз (при первой теме), материалы — по запросу; последние
    :data:`KEPT_SCORES` остаются в памяти."""

    def __init__(self, path: Optional[str] = None) -> None:
        self.path = pathlib.Path(path or library_dir())
        self.state = "не открыта"
        self._rows: Optional[Tuple[Dict[str, Any], ...]] = None
        self._by_id: Dict[str, Dict[str, Any]] = {}
        self._index: Optional[ScoreIndex] = None
        self.index_ms = 0.0  # сколько строился индекс поиска (лог старта: M7 считает запрос, не постройку)
        self._material = lru_cache(maxsize=KEPT_SCORES)(self._read_material)
        self._lock = threading.Lock()

    def rows(self) -> Tuple[Dict[str, Any], ...]:
        """Строки ``score_index`` (колонки :data:`_COLUMNS`); нет — пусто."""
        with self._lock:
            if self._rows is None:
                self._rows = self._read_index()
                self._by_id = {r["material_id"]: r for r in self._rows}
            return self._rows

    def index(self) -> ScoreIndex:
        """Индекс поиска (:class:`ScoreIndex`), строится при первом обращении; ``warm`` — заранее, в фоне."""
        rows = self.rows()
        with self._lock:
            if self._index is None:
                started = time.perf_counter()
                self._index = ScoreIndex(rows)
                self.index_ms = (time.perf_counter() - started) * 1000
            return self._index

    def warm(self) -> None:
        """Прочитать индекс и построить поиск в фоне (старт ноды): первая тема сета их не ждёт."""
        threading.Thread(target=self.index, name="rbx-score-index", daemon=True).start()

    def search(self, query: Optional[ThemeQuery], limit: int = THEME_HOOKS) -> Tuple[str, ...]:
        """Материалы темы по её строкам поиска (``ThemeHits.query``, одни с поиском мелодий RTTTL)."""
        return self.index().search(query, limit)

    def work_candidates(self, ref: WorkRef, limit: int = kn.WORK_SCORE_CANDIDATES,
                        hooks: Sequence[frozenset] = (), sung: bool = False) -> List[WorkCandidate]:
        """Партитуры-кандидаты произведения (:meth:`ScoreIndex.work_candidates`)."""
        return self.index().work_candidates(ref, limit, hooks, sung)

    def composer_role(self, word: WorkWord) -> Optional[bool]:
        """Слово заказа — композитор (:meth:`ScoreIndex.composer_role`); индекса нет — ``None``."""
        return self.index().composer_role(word)

    def composer_core(self, words: Sequence[WorkWord]) -> Tuple[WorkWord, ...]:
        """Слова, называющие одного композитора (:meth:`ScoreIndex.composer_core`)."""
        return self.index().composer_core(words)

    def _read_index(self) -> Tuple[Dict[str, Any], ...]:
        index = self.path / INDEX_FILE
        if not index.is_file():
            self.state = f"нет {index} — хуки RTTTL"
            return ()
        try:
            conn = sqlite3.connect(f"file:{index.as_posix()}?mode=ro", uri=True)
            try:
                known = {row[1] for row in conn.execute("PRAGMA table_info(score_index)")}
                columns = (*_COLUMNS, _WORDS) if _WORDS in known else _COLUMNS
                rows = conn.execute(f"SELECT {','.join(columns)} FROM score_index").fetchall()
            finally:
                conn.close()
        except sqlite3.Error as exc:
            self.state = f"{index}: {type(exc).__name__}: {exc} — хуки RTTTL"
            return ()
        self.state = f"{index}: партитур {len(rows)}"
        return tuple(dict(zip(columns, r)) for r in rows)

    def titles(self, ids: Sequence[str]) -> Dict[str, str]:
        """``{material_id: название}`` для голоса диджея (``engine.dj_lines``)."""
        self.rows()
        return {i: str(self._by_id[i]["title"]) for i in ids if i in self._by_id and self._by_id[i]["title"]}

    def source(self, material_id: str) -> Tuple[pathlib.Path, str]:
        """``(файл партитуры, жанры индекса)``: хор читает ноты в своём процессе (#5542). Нет такой — ``KeyError``."""
        self.rows()
        row = self._by_id[material_id]
        return self.path / str(row["file"]), str(row.get("genres") or "")

    def load(self, ids: Sequence[str]) -> Tuple[Dict[str, ScoreMaterial], List[str]]:
        """``({material_id: материал}, [причины пропуска])``."""
        self.rows()
        out: Dict[str, ScoreMaterial] = {}
        skipped: List[str] = []
        for mid in ids:
            try:
                out[mid] = self._material(mid)
            except (KeyError, OSError, ValueError, MaterialError) as exc:
                skipped.append(f"{mid}: {type(exc).__name__}: {exc}")
        return out, skipped

    def _read_material(self, material_id: str) -> ScoreMaterial:
        """JSON партитуры по колонке ``file``, валидатор ``material.py``."""
        material = from_json((self.path / str(self._by_id[material_id]["file"])).read_text(encoding="utf-8"))
        if material.material_id != material_id:
            raise MaterialError(f"в файле {material.material_id}")
        return material


class PlanMaterials(Mapping[str, ScoreMaterial]):
    """``{material_id: ScoreMaterial}`` треков плана для ``compose(materials=)``: JSON читается при первом обращении
    (компоновка трека N+1 — в фоне, не на пути звука), пропуск — строкой лога (``logger``), трек берёт хук темы."""

    def __init__(self, library: ScoreLibrary, ids: Sequence[str], logger: Any = None) -> None:
        self._library = library
        self._ids = tuple(dict.fromkeys(ids))
        self._log = logger

    def __getitem__(self, material_id: str) -> ScoreMaterial:
        if material_id not in self._ids:
            raise KeyError(material_id)
        found, skipped = self._library.load([material_id])
        if skipped and self._log is not None:
            self._log.warning(f"⚠️ [dj_set] материал пропущен: {'; '.join(skipped)}")
        return found[material_id]

    def __iter__(self):
        return iter(self._ids)

    def __len__(self) -> int:
        return len(self._ids)


def seed_plan(library: ScoreLibrary, profile: Any, seed: int, length: int, set_id: str, history: Sequence[Mapping],
              logger: Any, genre: Optional[str] = None, references: Sequence[str] = (),
              ask: SoundAsk = SoundAsk()) -> Any:
    """``seeded_plan`` с отбором годных материалов (#3500): негодные в очередь не попадают, каждый — строкой лога
    с причиной (та же, что отказ ``hook.material_hook`` в компоновке; ``references`` — RTTTL-эталоны темы, #3542),
    отбор — с замером (M7: ≤ 50 мс на запрос). ``ask`` — темп и тональность словами человека."""
    rejected: Dict[str, str] = {}
    started = time.perf_counter()
    materials = PlanMaterials(library, profile.materials, logger) if profile.materials else None

    def on_reject(material_id: str, why: str) -> None:
        logger.info(f"🎼 [dj_set] материал {material_id} не годится: {why}")

    plan = seeded_plan(profile, seed, n_tracks=length, set_id=set_id, history=history, materials=materials,
                       rejected=rejected, genre=genre,  # темп и окно — на сет; ``genre`` — окно словами человека
                       references=references, lazy_materials=True, on_reject=on_reject, ask=ask)
    if profile.materials:  # синхронно — только трек 1; материалы треков 2+ решаются при их компоновке (M7, #3542)
        logger.info(f"🎼 [dj_set] {set_id} отбор материалов {len(profile.materials)} шт. за "
                    f"{(time.perf_counter() - started) * 1000:.1f} мс: трек 1 — {plan.track(1).material}, "
                    f"негодных до него {len(rejected)}; треки 2+ — по очереди при компоновке")
    return plan


def track_materials(library: ScoreLibrary, plan: Any, logger: Any) -> Mapping[str, ScoreMaterial]:
    """Материалы треков плана для ``compose``: материал трека 1 читается здесь, при старте (замер M7 — в строку лога),
    остальные — при компоновке своего трека в фоне (:class:`PlanMaterials`). У ленивого плана (M7, #3542) материал
    трека 2+ решается при его компоновке — доступны все материалы темы."""
    first = plan.track(1).material if plan.tracks else None
    if first is None and plan.materials is None:
        return {}
    materials = PlanMaterials(library, [*([first] if first else []), *plan.profile.materials], logger)
    if first:
        started = time.perf_counter()
        loaded = materials.get(first)
        logger.info(f"🎼 [dj_set] {plan.set_id} материал трека 1: {first} "
                    f"{'загружен' if loaded is not None else 'НЕ загружен'} за "
                    f"{(time.perf_counter() - started) * 1000:.1f} мс")
    return materials


__all__ = ["DEFAULT_DIR", "ENV", "INDEX_FILE", "ScoreIndex", "ScoreLibrary", "PlanMaterials", "library_dir",
           "seed_plan", "track_materials"]
