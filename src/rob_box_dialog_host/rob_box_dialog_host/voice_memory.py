#!/usr/bin/env python3
"""
voice_memory.py  Cross-session persistent memory for the voice assistant.

Architecture mirrors EchoVault (github.com/mraza007/echovault):
  - SQLite + FTS5 for keyword search (always available, no dependencies)
  - sqlite-vec + Ollama nomic-embed-text for semantic vector search (optional)
  - Hybrid tiered search: FTS5 first; if results sparse -> also vector search -> merge by score
  - Thread-safe (Lock + WAL mode)
  - Zero idle cost: Ollama embedder is lazy -- only called when a turn is saved,
    retried after backoff if temporarily unavailable

Two stores:
  voice_turns      -- every user/assistant exchange (+ FTS5 index + optional vec)
  voice_facts      -- user preferences / habits / names (persists across sessions)

Schema: the migration stream of the core package (``rob_box_core.migrations``, 002_voice_memory.sql and on),
applied at init; ``migrations=()`` keeps the inline schema (what the robot runs, see ``__init__``).

Usage in DialogueNode:
    from rob_box_dialog_host.voice_memory import VoiceMemory

    # Init once at node startup
    self.voice_memory = VoiceMemory(db_path=tools_db_path())  # rob_box_core.tools_db

    # Reload context from previous sessions (turns go into the caller's own history;
    # the old ConversationHistory class was removed in PR-15 15a1, #3711)
    for turn in self.voice_memory.load_recent_turns(limit=15, exclude_current_session=True):
        restored.append((turn["role"], turn["content"]))

    # After every user message:
    self.voice_memory.save_turn("user", text)

    # After every assistant reply:
    self.voice_memory.save_turn("assistant", reply)

    # Hybrid search (used by MemorySearchTool):
    results = self.voice_memory.search("где находится кухня", limit=5)
"""

import logging
import os
import re
import sqlite3
import struct
import threading
import time
from datetime import datetime
from typing import Any, Dict, List, Optional, Sequence, Tuple

from rob_box_core import migrations as core_migrations

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Optional: sqlite-vec extension for vector search
# ---------------------------------------------------------------------------
try:
    import sqlite_vec  # pip install sqlite-vec

    _SQLITE_VEC_AVAILABLE = True
except ImportError:
    _SQLITE_VEC_AVAILABLE = False


# ---------------------------------------------------------------------------
# Ollama embeddings (lazy, gracefully degrades)
# ---------------------------------------------------------------------------


def query_words(query: str) -> List[str]:
    """Слова запроса: casefold + только буквы/цифры (#3890).

    Знаки препинания не часть слова: ``«чай,»`` раньше искалось как
    подстрока ``чай,`` и не находило ни факт, ни реплику. Одно общее
    правило токенизации для поиска по фактам и по FTS5-репликам.
    """
    return re.findall(r"\w+", query.casefold())


def _yo_fold(word: str) -> str:
    """``ё`` → ``е``: «пьёт» и «пьет» — одна форма (#4956)."""
    return word.replace("ё", "е")


#: Замкнутые словоизменительные семьи (#4956). Суффиксный стеммер их не
#: сводит: «еда»/«ест» и «пить»/«пьёт» — супплетивные корни, а на роботе
#: нет Ollama (``vec=no``), так что векторный fallback мёртв. Семья — точное
#: равенство формы, не префикс: «если» не «есть», «письмо» не «пить».
#: Расширять только вместе с тестом на ложного соседа.
_EAT_FORMS = frozenset(
    _yo_fold(w)
    for w in (
        "еда еды еде еду едой едою едам едами едах есть ест ем ешь едят едите ешьте ел ела ело ели"
    ).split()
)
_DRINK_FORMS = frozenset(
    _yo_fold(w)
    for w in (
        "пить пью пьешь пьёт пьет пьем пьём пьете пьёте пьют пей пейте пил пила пило пили"
    ).split()
)
_INFLECTION_FAMILIES = (_EAT_FORMS, _DRINK_FORMS)


def same_inflection(left: str, right: str) -> bool:
    """Одна замкнутая семья форм (#4956), иначе False.

    Не стеммер: «пицца»/«пиццу» по-прежнему разные (#3890), «чай» находится
    подстрокой как раньше. Сравниваются уже нормализованные токены
    (``query_words`` / ``casefold``).
    """
    a, b = _yo_fold(left), _yo_fold(right)
    return any(a in family and b in family for family in _INFLECTION_FAMILIES)


# Подстрока короче этого — не обобщение, а шум («а» внутри «жареный»).
# Целая подстрока токена и семьи форм этот порог не используют.
# Окончания не снимаются: «пицца» и «пиццу» — разные слова (#3890).
_MIN_SUBSTRING_CHARS = 3


def fact_overlap_score(fact: str, tokens: List[str]) -> float:
    """Сила совпадения запроса с фактом без вектора (#4956). 0 — промах.

    Приоритет, сверху вниз, векторный путь не участвует:

    * 1.0 — токен равен слову факта («чай» = «чай») или та же замкнутая
      семья форм (``same_inflection``: «еда»↔«ест»). Другая форма того же
      слова сюда не входит: «пицца» не «пиццу» (#3890);
    * 0.5 — слово факта содержит токен запроса целиком и длиннее его
      («лук» внутри «луковицу»). Обратное направление не считается:
      «луковица» не находит «лук», иначе «кухне» находила бы «не».

    Сравнение — по целым словам после casefold и ``ё``→``е``, не по куску
    внутри другого корня: «если» не находит «есть», «письмо» не находит
    «пить». Токен короче ``_MIN_SUBSTRING_CHARS`` в подстроку не идёт.
    Несколько токенов складываются (``fact_match_strength``) и режутся
    потолком 1.0.
    """
    return min(fact_match_strength(fact, tokens), 1.0)


def fact_match_strength(fact: str, tokens: List[str]) -> float:
    """Сумма совпадений слов запроса с фактом, без потолка: по ней факты
    идут в выдаче (``rank_fact_rows``).

    Счёт ``fact_overlap_score`` режется потолком 1.0, и по нему факт с обоими
    словами запроса «аудитория 101» не отличался от факта с одним
    «аудитория» - первыми шли более свежие записи про аудиторию 102
    (rob_box_project#5756: записи записной книжки маршрута код ищет по
    имени точки). Слово считается так же, как в ``fact_overlap_score``:
    1.0 - целое слово или семья форм, 0.5 - подстрока.
    """
    if not tokens:
        return 0.0
    fact_words = [_yo_fold(word) for word in query_words(fact)]
    total = 0.0
    for token in tokens:
        folded = _yo_fold(token)
        if len(folded) < _MIN_SUBSTRING_CHARS:
            continue
        if folded in fact_words or any(
            same_inflection(folded, word) for word in fact_words
        ):
            total += 1.0
        elif any(folded in word and folded != word for word in fact_words):
            total += 0.5
    return total


def rank_fact_rows(
    rows: Sequence[sqlite3.Row], tokens: List[str], limit: int
) -> List[Dict]:
    """Совпавшие факты по убыванию ``fact_match_strength``, не больше ``limit``.

    Факт, где нашлось больше слов запроса, идёт выше (#5756); счёт в выдаче -
    прежний ``fact_overlap_score`` с потолком 1.0. При равной силе побеждает
    более свежий: ``rows`` уже идут ``ORDER BY updated_at DESC``, стабильная
    сортировка это сохраняет. ``source`` остаётся ``"fact"`` — это поиск, не
    каталог (``fact_browse``). Вектор сюда не подмешивается.
    """
    if limit <= 0 or not tokens:
        return []
    ranked = [(fact_match_strength(row["fact"], tokens), row) for row in rows]
    ranked = [(strength, row) for strength, row in ranked if strength > 0.0]
    ranked.sort(key=lambda item: item[0], reverse=True)
    return [_fact_hit(row, min(strength, 1.0)) for strength, row in ranked[:limit]]


def _fact_hit(row: sqlite3.Row, score: float) -> Dict:
    """Строка ``voice_facts`` в контракт ``search()``."""
    return {
        "id": row["id"],
        "role": "fact",
        "content": row["fact"],
        "session_id": None,
        "speaker_id": row["speaker_id"],
        "category": row["category"],
        "timestamp": row["updated_at"],
        "score": score,
        "source": "fact",
        "kind": "fact",
    }


class OllamaEmbedder:
    """
    Calls Ollama /api/embeddings endpoint for nomic-embed-text (768d).

    Lazy initialization -- does not fail at construction if Ollama is down.
    After a failed attempt, backs off for `retry_interval` seconds before
    the next try so we do not spam error logs.

    Default model: nomic-embed-text
      - 768 dimensions
      - Multilingual, including Russian
      - MIT license, runs on CPU (< 300 MB RAM)
      - Pull: `ollama pull nomic-embed-text`
    """

    DEFAULT_MODEL = "nomic-embed-text"
    DEFAULT_DIM = 768

    def __init__(
        self,
        base_url: str = "http://localhost:11434",
        model: str = DEFAULT_MODEL,
        timeout: float = 5.0,
        retry_interval: float = 60.0,
    ):
        self.base_url = base_url.rstrip("/")
        self.model = model
        self.timeout = timeout
        self.retry_interval = retry_interval
        self._dim: Optional[int] = None
        self._last_failure: float = 0.0
        self._available: Optional[bool] = None  # None = untried

    @property
    def dim(self) -> Optional[int]:
        return self._dim

    def _in_backoff(self) -> bool:
        return (
            self._available is False
            and (time.time() - self._last_failure) < self.retry_interval
        )

    def embed(self, text: str) -> Optional[List[float]]:
        """
        Return embedding vector for text, or None if Ollama unavailable.

        Never raises -- callers should treat None as "vector search disabled".
        """
        if self._in_backoff():
            return None

        try:
            import httpx  # already in requirements.txt (via openai)

            resp = httpx.post(
                f"{self.base_url}/api/embeddings",
                json={"model": self.model, "prompt": text},
                timeout=self.timeout,
            )
            resp.raise_for_status()
            vec = resp.json()["embedding"]
            if self._dim is None:
                self._dim = len(vec)
            self._available = True
            return vec
        except Exception:
            self._available = False
            self._last_failure = time.time()
            return None

    def is_available(self) -> bool:
        """Quick non-blocking availability check (uses cached state)."""
        return self._available is True


def _catalog_when_search_empty(
    memory: "VoiceMemory",
    fact_hits: List[Dict],
    turn_hits: List[Dict],
    limit: int,
    speaker_id: Optional[str],
    browse_when_empty: bool,
) -> List[Dict]:
    """Каталог фактов, только если поиск пуст и его попросили (#4956).

    Семьи форм («еда»↔«ест», «пить»↔«пьёт») сводит ``same_inflection``
    в ``_fact_search``: на стенде Ollama нет (``vec=no``), вектор мёртв.
    Каталог — последний fallback для запроса, которого нет ни в факте, ни в
    реплике, и только по флагу: иначе он вытеснил бы найденные реплики.
    Дефолт False, чтобы прямой search() не ломал контракт #3890 (ложный
    запрос → []). Каталог просит memory_search (browse_when_empty=True).
    """
    if browse_when_empty and not fact_hits and not turn_hits:
        return _browse_facts(memory, limit, speaker_id=speaker_id)
    return fact_hits + turn_hits


def _browse_facts(
    memory: "VoiceMemory",
    limit: int,
    speaker_id: Optional[str] = None,
) -> List[Dict]:
    """Каталог фактов говорящего, свежие сверху (#4956).

    Детерминированный fallback без эмбеддингов (ADR-0148): вызывается
    из ``search()`` только когда и ``_fact_search``, и ``_search_turns``
    вернули пусто. Тот же скоуп спикера, что у ``get_facts``: запрошенный
    ``speaker_id`` плюс legacy-строки с ``speaker_id IS NULL``;
    ``speaker_id=None`` — все строки. ``score`` = 0.0, чтобы модель
    отличала каталог от подстрочного попадания (``source="fact"``, 1.0).
    """
    if limit <= 0:
        return []

    where = ""
    params: List[Any] = []
    if speaker_id:
        where = "WHERE (speaker_id = ? OR speaker_id IS NULL)"
        params.append(speaker_id)
    params.append(limit)

    try:
        with memory.lock:
            rows = memory.conn.execute(
                f"""
                SELECT id, fact, category, speaker_id, updated_at
                FROM voice_facts
                {where}
                ORDER BY updated_at DESC
                LIMIT ?
                """,
                params,
            ).fetchall()
    except sqlite3.OperationalError:
        return []

    return [
        {
            "id": r["id"],
            "role": "fact",
            "content": r["fact"],
            "session_id": None,
            "speaker_id": r["speaker_id"],
            "category": r["category"],
            "timestamp": r["updated_at"],
            "score": 0.0,
            "source": "fact_browse",
            "kind": "fact",
        }
        for r in rows
    ]


# ---------------------------------------------------------------------------
# VoiceMemory
# ---------------------------------------------------------------------------


class VoiceMemory:
    """
    Cross-session persistent memory for the ROBOX voice assistant.

    FTS5 keyword search always works.
    Vector search activates automatically once Ollama responds and
    sqlite-vec is installed.
    """

    # Hybrid search: if FTS returns fewer than this -> supplement with vector results
    FTS_MIN_RESULTS = 3

    def __init__(
        self,
        db_path: str,
        session_id: Optional[str] = None,
        migrations: Optional[Sequence[core_migrations.Migration]] = None,
        ollama_base_url: Optional[str] = None,
        ollama_model: str = OllamaEmbedder.DEFAULT_MODEL,
        ollama_timeout: float = 5.0,
    ):
        """
        Args:
            db_path:          Absolute path to SQLite file (created if missing).
            session_id:       Current session tag. Defaults to "YYYYMMDD_HHMMSS".
            migrations:       Migration stream; ``None`` -- the core package stream
                              (``rob_box_core.migrations.stream()``), ``()`` -- none, inline schema only.
            ollama_base_url:  Ollama HTTP base URL.
                              Default: env OLLAMA_BASE_URL or "http://localhost:11434".
            ollama_model:     Ollama embedding model. Default: "nomic-embed-text".
            ollama_timeout:   HTTP timeout per embedding request (seconds).
        """
        self.db_path = db_path
        self.session_id = session_id or datetime.now().strftime("%Y%m%d_%H%M%S")
        self.lock = threading.Lock()

        os.makedirs(os.path.dirname(os.path.abspath(db_path)), exist_ok=True)

        self.conn = sqlite3.connect(db_path, check_same_thread=False)
        self.conn.row_factory = sqlite3.Row

        with self.lock:
            self.conn.execute("PRAGMA foreign_keys = ON")
            self.conn.execute("PRAGMA journal_mode = WAL")
            self.conn.execute("PRAGMA synchronous = NORMAL")

        # Which stream. ``None`` -> the core package stream (``rob_box_core.migrations``, package data:
        # ADR-0167 Ш1а; it used to be ``migrations/`` at the checkout root, found 4 levels up from here).
        #
        # 🔴 KNOWN GAP (live 01.09): on the robot the old 4-levels-up path never existed in the ROS2-installed
        # layout (``.../site-packages/rob_box_voice/core/``), so the robot has always run the INLINE schema
        # (``_create_schema_inline``, a no-op against the pre-existing DB). Running the full stream against the
        # tools DB was tried and reverted: the stream covers SEVERAL unrelated databases (waypoints, music library,
        # github presets...) and hit a non-idempotent ``ALTER TABLE ... ADD COLUMN type`` in
        # ``006_music_github_presets.sql`` -- "duplicate column name: type". The robot host (``mcp_server``)
        # therefore passes ``migrations=()`` explicitly: same inline schema as before the move.
        # ``_ensure_speaker_id_columns`` below is the narrow, actually-safe fix: it repairs exactly the missing
        # column this class needs, regardless of which schema-setup path ran.
        self.migrations: Tuple[core_migrations.Migration, ...] = (
            core_migrations.stream() if migrations is None else tuple(migrations)
        )

        # Must run BEFORE _run_migrations(): on a pre-existing DB missing
        # the column, _create_schema_inline()'s own script fails with
        # "no such column: speaker_id" at its ``CREATE INDEX ...
        # ON voice_turns(speaker_id, ...)`` statement — the column has to
        # exist before that script runs, not after.
        self._ensure_speaker_id_columns()
        self._run_migrations()
        self._repair_fts_index()

        # Load sqlite-vec extension if available
        self._vec_loaded = self._load_vec_extension()

        # Embedder (lazy -- will try on first save_turn call)
        base_url = ollama_base_url or os.getenv(
            "OLLAMA_BASE_URL", "http://localhost:11434"
        )
        self.embedder = OllamaEmbedder(
            base_url=base_url,
            model=ollama_model,
            timeout=ollama_timeout,
        )

        # Restore stored embedding dim and ensure vec table exists
        stored_dim = self._get_meta_int("embedding_dim")
        if stored_dim and self._vec_loaded:
            self._ensure_vec_table(stored_dim)

    # ------------------------------------------------------------------
    # Schema management
    # ------------------------------------------------------------------

    def _run_migrations(self) -> None:
        """Apply pending SQL migrations (tracked by PRAGMA user_version); no stream -- inline schema."""
        if not self.migrations:
            self._create_schema_inline()
            return
        core_migrations.apply(self.conn, self.migrations, self.lock)

    def _create_schema_inline(self) -> None:
        """Schema without the migration stream (``migrations=()``: the robot host)."""
        schema = """
        CREATE TABLE IF NOT EXISTS voice_turns (
            id         INTEGER PRIMARY KEY AUTOINCREMENT,
            session_id TEXT NOT NULL,
            role       TEXT NOT NULL,
            content    TEXT NOT NULL,
            timestamp  REAL NOT NULL,
            speaker_id TEXT
        );
        CREATE INDEX IF NOT EXISTS idx_vt_session   ON voice_turns(session_id);
        CREATE INDEX IF NOT EXISTS idx_vt_timestamp ON voice_turns(timestamp);
        CREATE INDEX IF NOT EXISTS idx_vt_speaker_timestamp
            ON voice_turns(speaker_id, timestamp DESC);

        CREATE VIRTUAL TABLE IF NOT EXISTS voice_turns_fts USING fts5(
            content,
            content       = voice_turns,
            content_rowid = id,
            tokenize      = 'unicode61'
        );
        CREATE TRIGGER IF NOT EXISTS voice_turns_ai AFTER INSERT ON voice_turns BEGIN
            INSERT INTO voice_turns_fts(rowid, content) VALUES (new.id, new.content);
        END;
        CREATE TRIGGER IF NOT EXISTS voice_turns_au AFTER UPDATE OF content ON voice_turns BEGIN
            INSERT INTO voice_turns_fts(voice_turns_fts, rowid, content) VALUES ('delete', old.id, old.content);
            INSERT INTO voice_turns_fts(rowid, content) VALUES (new.id, new.content);
        END;
        CREATE TRIGGER IF NOT EXISTS voice_turns_ad AFTER DELETE ON voice_turns BEGIN
            INSERT INTO voice_turns_fts(voice_turns_fts, rowid, content) VALUES ('delete', old.id, old.content);
        END;

        CREATE TABLE IF NOT EXISTS voice_facts (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            fact TEXT NOT NULL,
            category TEXT NOT NULL DEFAULT 'general',
            speaker_id TEXT,
            created_at REAL NOT NULL,
            updated_at REAL NOT NULL
        );
        CREATE INDEX IF NOT EXISTS idx_vf_speaker_updated
            ON voice_facts(speaker_id, updated_at DESC);

        CREATE TABLE IF NOT EXISTS voice_memory_meta (
            key   TEXT PRIMARY KEY,
            value TEXT NOT NULL
        );
        """
        with self.lock, self.conn:
            self.conn.executescript(schema)

    def _ensure_speaker_id_columns(self) -> None:
        """Issue #1770, live 01.09 — repair a pre-migration-009 database.

        ``009_voice_memory_speaker_id.sql`` adds ``speaker_id`` to
        ``voice_turns``/``voice_facts`` via a plain (non-idempotent)
        ``ALTER TABLE``, but ``_run_migrations`` never actually reaches it
        on the deployed robot (see the comment on ``self.migrations``
        above) — every DB created before this column existed stays
        without it forever, and every query referencing ``speaker_id``
        (nearly all of them — see ``search``/``save_fact``/``save_turn``)
        raises ``sqlite3.OperationalError: no such column: speaker_id``.
        ``mcp_server._init_voice_memory`` catches that broadly and sets
        ``voice_memory = None``, so every memory tool answers "not
        initialized" — this is what actually reaches the user.

        Deliberately scoped to just the one column this class depends on,
        checked via ``PRAGMA table_info`` (so it is a true no-op on a
        database that already has it, unlike the migration's raw
        ``ALTER TABLE``) — see the ``006_music_github_presets.sql``
        incident in the ``self.migrations`` comment for why running the
        full shared migration stream against this DB is NOT safe.
        """
        with self.lock:
            existing_tables = {
                row[0]
                for row in self.conn.execute(
                    "SELECT name FROM sqlite_master WHERE type='table'"
                )
            }
            for table in ("voice_turns", "voice_facts"):
                if table not in existing_tables:
                    # Doesn't exist yet — the upcoming schema creation
                    # (inline or migration) builds it WITH speaker_id
                    # already, nothing to repair.
                    continue
                columns = {
                    row[1] for row in self.conn.execute(f"PRAGMA table_info({table})")
                }
                if "speaker_id" not in columns:
                    with self.conn:
                        self.conn.execute(
                            f"ALTER TABLE {table} ADD COLUMN speaker_id TEXT"
                        )
                    # Index creation deliberately left to the schema step
                    # that runs right after this — it already carries
                    # ``CREATE INDEX IF NOT EXISTS`` on these columns.

    def _repair_fts_index(self) -> None:
        """Restore FTS triggers and rebuild only a stale external-content index.

        ``CREATE TRIGGER IF NOT EXISTS`` in migration 002 only runs while that
        migration is pending. Existing databases therefore never recover if
        an import or manual maintenance bypassed/dropped the triggers, leaving
        ``voice_turns`` populated but ``voice_turns_fts`` empty or stale.
        FTS5's integrity check detects drift without re-tokenizing a healthy
        index; ``rebuild`` is issued only after that check fails.
        """
        triggers_sql = """
        CREATE TRIGGER IF NOT EXISTS voice_turns_ai AFTER INSERT ON voice_turns BEGIN
            INSERT INTO voice_turns_fts(rowid, content) VALUES (new.id, new.content);
        END;
        CREATE TRIGGER IF NOT EXISTS voice_turns_au AFTER UPDATE OF content ON voice_turns BEGIN
            INSERT INTO voice_turns_fts(voice_turns_fts, rowid, content) VALUES ('delete', old.id, old.content);
            INSERT INTO voice_turns_fts(rowid, content) VALUES (new.id, new.content);
        END;
        CREATE TRIGGER IF NOT EXISTS voice_turns_ad AFTER DELETE ON voice_turns BEGIN
            INSERT INTO voice_turns_fts(voice_turns_fts, rowid, content) VALUES ('delete', old.id, old.content);
        END;
        """
        try:
            with self.lock, self.conn:
                self.conn.executescript(triggers_sql)
                try:
                    self.conn.execute(
                        "INSERT INTO voice_turns_fts(voice_turns_fts, rank) "
                        "VALUES ('integrity-check', 1)"
                    )
                except sqlite3.DatabaseError:
                    self.conn.execute(
                        "INSERT INTO voice_turns_fts(voice_turns_fts) VALUES ('rebuild')"
                    )
        except sqlite3.DatabaseError:
            # A partially migrated database must not prevent voice startup.
            logger.warning("VoiceMemory FTS5 repair failed", exc_info=True)

    # ------------------------------------------------------------------
    # sqlite-vec extension
    # ------------------------------------------------------------------

    def _load_vec_extension(self) -> bool:
        """Load sqlite-vec extension. Returns True if successful."""
        if not _SQLITE_VEC_AVAILABLE:
            return False
        try:
            with self.lock:
                self.conn.enable_load_extension(True)
                sqlite_vec.load(self.conn)
                self.conn.enable_load_extension(False)
            return True
        except Exception:
            return False

    def _ensure_vec_table(self, dim: int) -> bool:
        """
        Create voice_turns_vec(dim) if it does not exist yet.
        On dimension mismatch: drops and recreates (reindex needed).
        Returns True if the table is ready.
        """
        if not self._vec_loaded:
            return False
        stored = self._get_meta_int("embedding_dim")
        if stored and stored != dim:
            # Dimension changed (different model) -- drop and recreate
            with self.lock, self.conn:
                self.conn.execute("DROP TABLE IF EXISTS voice_turns_vec")
            self._set_meta("embedding_dim", str(dim))
        elif stored is None:
            self._set_meta("embedding_dim", str(dim))

        try:
            with self.lock, self.conn:
                self.conn.execute(
                    f"CREATE VIRTUAL TABLE IF NOT EXISTS voice_turns_vec "
                    f"USING vec0(rowid INTEGER PRIMARY KEY, embedding float[{dim}])"
                )
            return True
        except Exception:
            return False

    def _has_vec_table(self) -> bool:
        with self.lock:
            row = self.conn.execute(
                "SELECT name FROM sqlite_master WHERE type='table' AND name='voice_turns_vec'"
            ).fetchone()
        return row is not None

    # ------------------------------------------------------------------
    # Meta helpers
    # ------------------------------------------------------------------

    def _get_meta(self, key: str) -> Optional[str]:
        try:
            with self.lock:
                row = self.conn.execute(
                    "SELECT value FROM voice_memory_meta WHERE key = ?", (key,)
                ).fetchone()
            return row["value"] if row else None
        except Exception:
            return None

    def _get_meta_int(self, key: str) -> Optional[int]:
        val = self._get_meta(key)
        return int(val) if val is not None else None

    def _set_meta(self, key: str, value: str) -> None:
        with self.lock, self.conn:
            self.conn.execute(
                "INSERT OR REPLACE INTO voice_memory_meta (key, value) VALUES (?, ?)",
                (key, value),
            )

    # ------------------------------------------------------------------
    # Conversation turns
    # ------------------------------------------------------------------

    def save_turn(
        self,
        role: str,
        content: str,
        session_id: Optional[str] = None,
        speaker_id: Optional[str] = None,
    ) -> int:
        """
        Persist one dialogue turn and (optionally) its embedding vector.

        Args:
            role:       "user" or "assistant".
            content:    Message text.
            session_id: Override session; defaults to current session.
            speaker_id: Voice-biometric user id (from ``speaker_id_node``).
                        ``None`` ⇒ row is treated as global / shared.

        Returns:
            Row ID, or -1 if content is empty.
        """
        if not content or not content.strip():
            return -1

        sid = session_id or self.session_id
        with self.lock, self.conn:
            cur = self.conn.execute(
                "INSERT INTO voice_turns "
                "(session_id, role, content, timestamp, speaker_id) "
                "VALUES (?, ?, ?, ?, ?)",
                (sid, role, content.strip(), time.time(), speaker_id),
            )
            rowid = cur.lastrowid

        # Generate and store embedding (non-blocking: failure is silent)
        self._embed_and_store(rowid, content)
        return rowid

    def _embed_and_store(self, rowid: int, text: str) -> None:
        """Generate embedding for text and store in vec table (best-effort)."""
        vec = self.embedder.embed(text)
        if vec is None:
            return  # Ollama not available yet

        # Ensure vec table exists with correct dim
        if not self._has_vec_table():
            ok = self._ensure_vec_table(len(vec))
            if not ok:
                return

        stored_dim = self._get_meta_int("embedding_dim")
        if stored_dim and len(vec) != stored_dim:
            return  # Dimension mismatch -- skip silently

        try:
            vec_bytes = struct.pack(f"{len(vec)}f", *vec)
            with self.lock, self.conn:
                self.conn.execute(
                    "INSERT OR REPLACE INTO voice_turns_vec (rowid, embedding) VALUES (?, ?)",
                    (rowid, vec_bytes),
                )
        except Exception:
            pass

    def load_recent_turns(
        self,
        limit: int = 20,
        exclude_current_session: bool = False,
        speaker_id: Optional[str] = None,
    ) -> List[Dict]:
        """
        Return recent turns in chronological order (oldest first).

        Intended for startup context restoration: the caller puts the turns into its own history.

        Args:
            limit:                    Max number of turns.
            exclude_current_session:  Skip current session (avoid duplicates).
            speaker_id:               If given, restrict to turns whose
                                      ``speaker_id`` matches OR is NULL
                                      (NULL = global / pre-migration, visible
                                      to anyone). Pass ``None`` to return all
                                      turns regardless of speaker.
        """
        clauses: List[str] = []
        params: List[Any] = []
        if exclude_current_session:
            clauses.append("session_id != ?")
            params.append(self.session_id)
        if speaker_id:
            # Personal scope: same speaker OR legacy global rows.
            clauses.append("(speaker_id = ? OR speaker_id IS NULL)")
            params.append(speaker_id)
        where = ("WHERE " + " AND ".join(clauses)) if clauses else ""
        params.append(limit)
        q = (
            "SELECT id, session_id, role, content, timestamp, speaker_id "
            f"FROM voice_turns {where} "
            "ORDER BY timestamp DESC LIMIT ?"
        )
        with self.lock:
            rows = self.conn.execute(q, params).fetchall()
        return list(reversed([dict(r) for r in rows]))

    # ------------------------------------------------------------------
    # Hybrid search (FTS5 + optional vector, tiered like EchoVault)
    # ------------------------------------------------------------------

    def search(
        self,
        query: str,
        limit: int = 5,
        speaker_id: Optional[str] = None,
        browse_when_empty: bool = False,
    ) -> List[Dict]:
        """
        Search stored user facts AND conversation turns (issue #2793).

        Before this fix, ``memory_save`` persisted to ``voice_facts`` while
        this method only ever read ``voice_turns`` -- a fact saved seconds
        earlier could never be found again, and the LLM told the user
        "sorry, my memory is broken" (see the issue's live E2E transcript:
        facts=4 turns=0 in the run's DB, yet ``memory_search`` came back
        empty). ``voice_facts`` is searched first since it is the store
        ``memory_save`` actually writes to in production; whatever slots
        remain under ``limit`` are filled with matching conversation turns,
        kept for callers that still rely on the original turns-only
        contract (and for the day ``voice_turns`` gets a writer again).

        Strategy for the turns half (mirrors EchoVault tiered_search):
          1. FTS5 BM25 keyword search -- fast, always available.
          2. If FTS returns < FTS_MIN_RESULTS AND Ollama is available:
             also run vector search, merge by score, deduplicate.

        Args:
            query:      Natural language or keyword query (Russian / English).
            limit:      Max number of results (facts + turns combined).
            speaker_id: When given, restrict results to rows belonging to
                        ``speaker_id`` OR legacy global rows (NULL).
                        ``None`` returns all rows regardless of speaker
                        (used by the LLM with no current biometric context).
            browse_when_empty: If True and both fact and turn searches are
                        empty, return the speaker's fact catalog
                        (``source="fact_browse"``, #4956) instead of ``[]``.
                        Default False keeps the #3890 contract for direct
                        callers.

        Returns:
            List of dicts: {id, session_id, role, content, timestamp,
            speaker_id, score, source, kind}.
            ``kind`` = "fact" | "turn" -- new in #2793 so callers
            (``MemorySearchTool``) can tell a saved fact apart from a
            historical conversation line instead of presenting both as an
            undifferentiated "turn". ``source`` = "fact" | "fts" | "vec" |
            "hybrid" | "fact_browse" (только при ``browse_when_empty=True``
            и пустом поиске, #4956).
        """
        if not query or not query.strip() or limit <= 0:
            return []

        fact_hits = self._fact_search(query, limit, speaker_id=speaker_id)

        remaining = limit - len(fact_hits)
        turn_hits = (
            self._search_turns(query, remaining, speaker_id=speaker_id)
            if remaining > 0
            else []
        )
        for hit in turn_hits:
            hit.setdefault("kind", "turn")

        # #4956: решение о каталоге — в _catalog_when_search_empty, не в этом
        # методе: ветка здесь подняла бы WMC класса выше baseline (ADR-0145).
        return _catalog_when_search_empty(
            self,
            fact_hits,
            turn_hits,
            limit,
            speaker_id,
            browse_when_empty=browse_when_empty,
        )

    def _search_turns(
        self,
        query: str,
        limit: int,
        speaker_id: Optional[str] = None,
    ) -> List[Dict]:
        """Hybrid tiered search over ``voice_turns`` only.

        This is the pre-#2793 body of ``search()`` -- unchanged behaviour,
        just split out so the public ``search()`` can also consult
        ``voice_facts`` (see its docstring).
        """
        if limit <= 0:
            return []

        fts_results = self._fts_search(query, limit, speaker_id=speaker_id)

        # Supplement with vector search if results are sparse
        if len(fts_results) < self.FTS_MIN_RESULTS and self.embedder.is_available():
            vec_results = self._vector_search(query, limit, speaker_id=speaker_id)
            merged = self._merge_results(fts_results, vec_results, limit)
            return merged

        return fts_results

    def _fact_search(
        self,
        query: str,
        limit: int,
        speaker_id: Optional[str] = None,
    ) -> List[Dict]:
        """Keyword search over ``voice_facts`` (issue #2793).

        No FTS5 index exists for ``voice_facts`` (a handful of short rows
        per user, not a corpus worth indexing), so this filters in Python
        with ``str.casefold`` rather than SQL ``LIKE``/``LOWER`` -- SQLite's
        built-in ``LOWER()`` only folds ASCII, so a raw SQL ``LOWER(fact)
        LIKE ?`` silently never matches Cyrillic (the primary language
        here). Matching and rank live in ``rank_fact_rows`` (#4956): whole
        token or inflection family first, then a word-level substring
        fallback. That fallback does not replace the vector path of
        ``_search_turns`` — facts have no embedding index, and on the robot
        Ollama is down (``vec=no``). Respects the same speaker scoping rule
        as ``save_fact``/``get_facts``: ``speaker_id`` OR legacy NULL rows.
        """
        if limit <= 0:
            return []
        tokens = query_words(query)
        if not tokens:
            return []

        where = ""
        params: List[Any] = []
        if speaker_id:
            where = "WHERE (speaker_id = ? OR speaker_id IS NULL)"
            params.append(speaker_id)

        try:
            with self.lock:
                rows = self.conn.execute(
                    f"""
                    SELECT id, fact, category, speaker_id,
                           created_at, updated_at
                    FROM voice_facts
                    {where}
                    ORDER BY updated_at DESC
                    """,
                    params,
                ).fetchall()
        except sqlite3.OperationalError:
            return []

        return rank_fact_rows(rows, tokens, limit)

    def _speaker_clause(self, speaker_id: Optional[str]) -> Tuple[str, list]:
        """
        Build a ``(sql_clause, params)`` fragment that scopes a SELECT on
        ``voice_turns`` to a single biometric speaker. Centralised so every
        search path applies the same personal-vs-global rule.

        Returns an empty clause when ``speaker_id`` is falsy, so callers
        that pre-migration or admin tooling get the unfiltered rows.
        """
        if not speaker_id:
            return "", []
        return "(vt.speaker_id = ? OR vt.speaker_id IS NULL)", [speaker_id]

    def _fts_search(
        self,
        query: str,
        limit: int,
        speaker_id: Optional[str] = None,
    ) -> List[Dict]:
        """FTS5 BM25 search using a normalized prefix-OR query."""
        tokens = [f'"{w}"*' for w in query_words(query)]
        if not tokens:
            return []
        fts_query = " OR ".join(tokens)
        speaker_clause, speaker_params = self._speaker_clause(speaker_id)
        where = f"WHERE voice_turns_fts MATCH ? {('AND ' + speaker_clause) if speaker_clause else ''}"
        try:
            with self.lock:
                rows = self.conn.execute(
                    f"""
                    SELECT vt.id, vt.session_id, vt.role, vt.content, vt.timestamp,
                           vt.speaker_id,
                           (-bm25(voice_turns_fts)) AS score
                    FROM voice_turns_fts
                    JOIN voice_turns vt ON vt.id = voice_turns_fts.rowid
                    {where}
                    ORDER BY score DESC
                    LIMIT ?
                    """,
                    (fts_query, *speaker_params, limit),
                ).fetchall()
            return [{**dict(r), "source": "fts"} for r in rows]
        except sqlite3.OperationalError:
            return []

    def _vector_search(
        self,
        query: str,
        limit: int,
        speaker_id: Optional[str] = None,
    ) -> List[Dict]:
        """Semantic vector search via sqlite-vec KNN."""
        if not self._has_vec_table():
            return []

        vec = self.embedder.embed(query)
        if vec is None:
            return []

        vec_bytes = struct.pack(f"{len(vec)}f", *vec)
        speaker_clause, speaker_params = self._speaker_clause(speaker_id)
        where = f"WHERE v.embedding MATCH ? AND k = ? {('AND ' + speaker_clause) if speaker_clause else ''}"
        try:
            with self.lock:
                rows = self.conn.execute(
                    f"""
                    SELECT vt.id, vt.session_id, vt.role, vt.content, vt.timestamp,
                           vt.speaker_id,
                           (1.0 - v.distance) AS score
                    FROM voice_turns_vec v
                    JOIN voice_turns vt ON vt.id = v.rowid
                    {where}
                    ORDER BY v.distance
                    """,
                    (vec_bytes, limit, *speaker_params),
                ).fetchall()
            return [{**dict(r), "source": "vec"} for r in rows]
        except sqlite3.OperationalError:
            return []

    def _merge_results(
        self,
        fts: List[Dict],
        vec: List[Dict],
        limit: int,
    ) -> List[Dict]:
        """Merge FTS + vector results, deduplicate by id, sort by score."""
        seen: set = set()
        merged: List[Dict] = []
        for item in fts:
            item = dict(item)
            item["source"] = "hybrid"
            seen.add(item["id"])
            merged.append(item)
        for item in vec:
            if item["id"] not in seen:
                item = dict(item)
                item["source"] = "hybrid"
                seen.add(item["id"])
                merged.append(item)
        merged.sort(key=lambda x: x.get("score", 0), reverse=True)
        return merged[:limit]

    # ------------------------------------------------------------------
    # User facts / preferences
    # ------------------------------------------------------------------

    def save_fact(
        self,
        fact: str,
        category: str = "general",
        speaker_id: Optional[str] = None,
    ) -> int:
        """
        Store a user fact or preference.

        Args:
            fact:       Human-readable text, e.g. "User prefers short answers".
            category:   'preference' | 'habit' | 'name' | 'general'.
            speaker_id: Voice-biometric user id (from ``speaker_id_node``).
                        ``None`` ⇒ row is treated as global / shared.

        Returns:
            Row ID.
        """
        now = time.time()
        with self.lock, self.conn:
            cur = self.conn.execute(
                "INSERT INTO voice_facts "
                "(fact, category, created_at, updated_at, speaker_id) "
                "VALUES (?, ?, ?, ?, ?)",
                (fact, category, now, now, speaker_id),
            )
            return cur.lastrowid

    def update_fact(self, fact_id: int, fact: str) -> bool:
        """Update an existing fact text. Returns True if updated."""
        with self.lock, self.conn:
            cur = self.conn.execute(
                "UPDATE voice_facts SET fact = ?, updated_at = ? WHERE id = ?",
                (fact, time.time(), fact_id),
            )
            return cur.rowcount > 0

    def delete_fact(self, fact_id: int) -> bool:
        """Delete a fact by ID. Returns True if deleted."""
        with self.lock, self.conn:
            cur = self.conn.execute("DELETE FROM voice_facts WHERE id = ?", (fact_id,))
            return cur.rowcount > 0

    def get_facts(
        self,
        category: Optional[str] = None,
        limit: int = 20,
        speaker_id: Optional[str] = None,
    ) -> List[Dict]:
        """
        Retrieve stored user facts.

        Args:
            category:   Optional filter ('preference', 'habit', 'name', 'general').
            limit:      Max results.
            speaker_id: If given, restrict to facts belonging to ``speaker_id``
                        OR legacy global rows (NULL). ``None`` returns all
                        facts regardless of speaker.

        Returns:
            List of {id, fact, category, speaker_id, created_at, updated_at}.
        """
        clauses: List[str] = []
        params: List[Any] = []
        if category:
            clauses.append("category = ?")
            params.append(category)
        if speaker_id:
            # Personal scope: same speaker OR legacy global rows.
            clauses.append("(speaker_id = ? OR speaker_id IS NULL)")
            params.append(speaker_id)
        where = ("WHERE " + " AND ".join(clauses)) if clauses else ""
        params.append(limit)
        q = (
            "SELECT id, fact, category, speaker_id, created_at, updated_at "
            f"FROM voice_facts {where} "
            "ORDER BY updated_at DESC LIMIT ?"
        )
        with self.lock:
            rows = self.conn.execute(q, params).fetchall()
        return [dict(r) for r in rows]

    def format_facts_for_prompt(
        self,
        speaker_id: Optional[str] = None,
    ) -> str:
        """
        Format stored facts as a string block for injection into system prompt.

        Args:
            speaker_id: Pass to scope the block to a single biometric user.
                        ``None`` returns all facts.

        Returns:
            Multi-line string, or empty string if no facts.
        """
        facts = self.get_facts(speaker_id=speaker_id)
        if not facts:
            return ""
        lines = [f"- {f['fact']}" for f in facts]
        return "Known user facts:\n" + "\n".join(lines)

    # ------------------------------------------------------------------
    # Context for MCP memory_context tool
    # ------------------------------------------------------------------

    def get_context(
        self,
        limit: int = 10,
        query: Optional[str] = None,
        speaker_id: Optional[str] = None,
    ) -> Dict:
        """
        Get memory context for injection into LLM (used by MemoryContextTool).

        Args:
            speaker_id: Pass to scope both ``recent_turns`` and ``facts`` to
                        a single biometric user (issue #1770). ``None``
                        returns all rows regardless of speaker (the legacy
                        global pool).

        Returns:
            Dict with keys: recent_turns, facts, total_turns, sessions, vec_enabled
        """
        if query:
            turns = self.search(query, limit=limit, speaker_id=speaker_id)
        else:
            turns = self.load_recent_turns(
                limit=limit,
                exclude_current_session=True,
                speaker_id=speaker_id,
            )

        stats = self.get_stats()
        return {
            "recent_turns": turns,
            "facts": self.get_facts(speaker_id=speaker_id),
            "total_turns": stats["turn_count"],
            "sessions": stats["session_count"],
            "vec_enabled": self._has_vec_table() and self.embedder.is_available(),
            "current_session": self.session_id,
        }

    # ------------------------------------------------------------------
    # Stats & maintenance
    # ------------------------------------------------------------------

    def get_stats(self) -> Dict:
        """Return memory statistics."""
        with self.lock:
            turn_count = self.conn.execute(
                "SELECT COUNT(*) FROM voice_turns"
            ).fetchone()[0]
            session_count = self.conn.execute(
                "SELECT COUNT(DISTINCT session_id) FROM voice_turns"
            ).fetchone()[0]
            fact_count = self.conn.execute(
                "SELECT COUNT(*) FROM voice_facts"
            ).fetchone()[0]

        vec_count = 0
        if self._has_vec_table():
            try:
                with self.lock:
                    vec_count = self.conn.execute(
                        "SELECT COUNT(*) FROM voice_turns_vec"
                    ).fetchone()[0]
            except Exception:
                pass

        try:
            db_size_kb = os.path.getsize(self.db_path) // 1024
        except OSError:
            db_size_kb = 0

        return {
            "turn_count": turn_count,
            "session_count": session_count,
            "fact_count": fact_count,
            "vec_count": vec_count,
            "db_size_kb": db_size_kb,
            "vec_enabled": self._has_vec_table(),
            "ollama_available": self.embedder.is_available(),
            "current_session": self.session_id,
        }

    def prune_older_than(self, days: int = 30) -> int:
        """Delete conversation turns older than N days. Returns deleted count."""
        cutoff = time.time() - days * 86400
        with self.lock, self.conn:
            cur = self.conn.execute(
                "DELETE FROM voice_turns WHERE timestamp < ?", (cutoff,)
            )
            return cur.rowcount

    def reindex_embeddings(self, progress_callback=None) -> Dict:
        """
        Re-embed all turns using current Ollama model.

        Call this after:
        - Changing Ollama model
        - First time Ollama becomes available after a long offline period

        Returns:
            Dict: {indexed, skipped, total, dim}
        """
        if not self.embedder.is_available():
            return {
                "indexed": 0,
                "skipped": 0,
                "total": 0,
                "dim": None,
                "error": "Ollama not available",
            }

        # Probe dimension
        probe = self.embedder.embed("probe")
        if probe is None:
            return {
                "indexed": 0,
                "skipped": 0,
                "total": 0,
                "dim": None,
                "error": "Failed to get embedding",
            }

        dim = len(probe)
        self._ensure_vec_table(dim)

        with self.lock:
            turns = self.conn.execute(
                "SELECT id, content FROM voice_turns ORDER BY id"
            ).fetchall()

        total = len(turns)
        indexed = 0
        skipped = 0

        for i, row in enumerate(turns):
            vec = self.embedder.embed(row["content"])
            if vec is None:
                skipped += 1
                continue
            vec_bytes = struct.pack(f"{len(vec)}f", *vec)
            try:
                with self.lock, self.conn:
                    self.conn.execute(
                        "INSERT OR REPLACE INTO voice_turns_vec (rowid, embedding) VALUES (?, ?)",
                        (row["id"], vec_bytes),
                    )
                indexed += 1
            except Exception:
                skipped += 1

            if progress_callback:
                progress_callback(i + 1, total)

        return {"indexed": indexed, "skipped": skipped, "total": total, "dim": dim}

    def close(self) -> None:
        """Close the database connection gracefully."""
        try:
            with self.lock:
                self.conn.close()
        except Exception:
            pass
