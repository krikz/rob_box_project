"""Хор по нотам (#5542): исполнитель. Песня поётся один раз, дальше играет с диска.

Раскладывает и поёт дочерний процесс :mod:`.choir_render` (nice 19): нода, дека и речь его не ждут. Готовое — запись
библиотеки генераций ``kind="choir"``: ключ — ноты и версия раскладки, теги — названия, которыми эту песню просили.
Отменённая песня допевается впрок; просят другую — бросается на полуслове (:meth:`ChoirMaker.abandon`). Песня, где
солирует зверь (:mod:`.beasts`), и рэп хором — отдельные записи: просьба «спой хором» их не берёт.
"""

from __future__ import annotations

import json
import logging
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from rob_box_dialog.words import name_tokens
from rob_box_music.arrange.new_song import SongText

from ...chimera_host.invoke import ChimeraHost
from ..search import stem
from .beasts import SINGS
from .choir_lips import LIPS_FILE
from .quota import enforce_quota

_LOG = logging.getLogger(__name__)

KIND = "choir"  # ``generated_tracks.kind``, первый тег записи и ``pending`` ответа тула
PROVIDER = "chimera"
VERSION = 1  # раскладка изменилась на слух — прибавить: прежние записи больше не берутся
RENDER_MODULE = "rob_box_mcp_tools.engine.gen.choir_render"
RENDER_TIMEOUT_S = 240.0  # Pi 5: песня в 30–70 с считается 53–105 с
ABANDON_WAIT_S = 3.0  # столько ждать, пока брошенная песня освободит голоса
POLL_S = 0.2  # как часто счёт смотрит, не бросили ли песню
SHELF_ROWS = 10000
_VERSION_MARK = f":v{VERSION}"
#: Исполнитель записи (:func:`performer`), где слова читают хором, и чем ключи рэпа и зверя-солиста отличаются от ключа
#: хора на тех же нотах.
RAP = "rap"
_SINGER_MARK, _RAP_MARK = ":by-", f":{RAP}"


@dataclass(frozen=True)
class ChoirPiece:
    """Что петь: ноты — ``record`` (запись каталога рингтонов) или ``score`` (файл партитуры) и ``theme`` — рингтоны
    того же произведения: по ним в партитуре узнают тему. У новой песни — слова ``song``, зерно мелодии ``seed``,
    ``seconds`` — сколько ей звучать, и ``under`` — пьеса, на мелодию которой лягут слова. ``folk`` — народная песня со
    своими словами (:mod:`.folk_words`). ``names`` — названия, по которым готовый хор найдут снова; ``work`` —
    произведение каталога: у него бывает несколько записей. ``singer`` — зверь-солист, ``guest`` — зверь, который
    споёт вступление и проигрыш; ``rap`` — слова ``song`` читают, а не поют."""

    title: str
    source_id: str
    names: Tuple[str, ...] = ()
    record: Optional[Mapping[str, Any]] = None
    score: str = ""
    genres: str = ""
    work: str = ""
    song: Optional[SongText] = None
    seed: int = 0
    seconds: Optional[float] = None
    under: Optional["ChoirPiece"] = None
    theme: Tuple[str, ...] = ()
    folk: Any = None
    singer: str = ""
    guest: str = ""
    rap: bool = False

    @property
    def request_key(self) -> str:
        way = f"{_SINGER_MARK}{self.singer}" if self.singer else _RAP_MARK if self.rap else ""
        return f"{KIND}:{self.source_id}{way}{_VERSION_MARK}"

    @property
    def track_title(self) -> str:
        """Название записи в библиотеке."""
        return f"{self.title} ({SINGS[self.singer] if self.singer else 'рэп хором' if self.rap else 'хор'})"

    @property
    def lyrics(self) -> str:
        """Слова новой или народной песни для записи библиотеки."""
        if self.folk is not None:
            return str(self.folk.text)
        parts = (self.song.verse, self.song.chorus, self.song.second) if self.song is not None else ()
        return "\n\n".join("\n".join(part) for part in parts)

    @property
    def notes(self) -> Dict[str, Any]:
        """Ноты пьесы для заказа: запись каталога или партитура с рингтонами её темы."""
        if self.record is not None:
            return {"record": dict(self.record)}
        return {"score": self.score, "theme": list(self.theme)}

    def order(self, out: Path) -> Dict[str, Any]:
        """Заказ для :mod:`.choir_render`."""
        what: Dict[str, Any] = self.notes if self.song is None else {"words": asdict(self.song), "seed": self.seed}
        if self.folk is not None:
            what["folk"] = asdict(self.folk)
        if self.seconds:
            what["seconds"] = self.seconds
        if self.under is not None:
            what["under"] = {"title": self.under.title, **self.under.notes}
        what.update({name: value for name, value in (("singer", self.singer), ("guest", self.guest), ("rap", self.rap))
                     if value})
        return {"title": self.title, "genres": self.genres, "out": str(out), **what}


@dataclass(frozen=True)
class ChoirTrack:
    """Итог заказа; ``reason`` — провал, песни нет."""

    track_id: str = ""
    title: str = ""
    reason: str = ""


def performer(row: Mapping[str, Any]) -> str:
    """Кто поёт запись: зверь-солист, :data:`RAP` — её читают хором, обычный хор — пусто."""
    key = str(row.get("request_key") or "").rsplit(":", 1)[0]
    if key.endswith(_RAP_MARK):
        return RAP
    return key.rsplit(_SINGER_MARK, 1)[1] if _SINGER_MARK in key else ""


def name_key(name: str) -> Tuple[str, ...]:
    """Название для сверки: основы его слов по порядку."""
    return tuple(stem(word) for word in name_tokens(name))


def render_answer(stdout: bytes, stderr: bytes) -> Dict[str, Any]:
    """Ответ дочернего процесса — последняя строка stdout; процесс упал без ответа — хвост stderr."""
    lines = [line for line in stdout.decode("utf-8", "replace").splitlines() if line.strip()]
    try:
        answer = json.loads(lines[-1]) if lines else None
    except ValueError:
        answer = None
    if isinstance(answer, dict):
        return answer
    return {"ok": False, "error": stderr.decode("utf-8", "replace").strip()[-300:] or "ответа нет"}


def _kill(child: Any) -> None:
    """Снять счёт вместе с голосами: каждый поёт свой процесс движка."""
    try:
        os.killpg(child.pid, signal.SIGKILL)
    except (AttributeError, OSError):  # на Windows групп нет, на роботе процесс мог кончиться сам
        child.kill()


def run_render(cmd: Sequence[str], *, timeout: float, stop: threading.Event) -> Any:
    """``subprocess.run`` для счёта, который можно бросить: взведён ``stop`` или вышел ``timeout`` — процессы сняты,
    ``SubprocessError``."""
    with subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          start_new_session=True) as child:
        ends = time.monotonic() + timeout
        while True:
            try:
                out, err = child.communicate(timeout=POLL_S)
                return subprocess.CompletedProcess(cmd, child.returncode, out, err)
            except subprocess.TimeoutExpired:
                if not stop.is_set() and time.monotonic() < ends:
                    continue
            _kill(child)
            child.communicate()
            why = "брошена: голоса нужны другой" if stop.is_set() else f"дольше {timeout:g} с"
            raise subprocess.SubprocessError(why)


class ChoirMaker:
    """``library`` — ленивый доступ к библиотеке генераций (она поднимается позже движка), ``host`` — движок голосов.
    Вид записей и конец их ключа с версией раскладки — у класса: так же поётся и битбокс (:mod:`.beatbox`)."""

    kind = KIND
    version_mark = _VERSION_MARK

    def __init__(self, library: Callable[[], Any], *, host: Any = None, log: Callable[[], Any] = lambda: _LOG,
                 run: Callable[..., Any] = run_render, clock: Callable[[], float] = time.monotonic,
                 spawn: Optional[Callable[[Callable[[], None]], None]] = None) -> None:
        self._library, self._host, self._log = library, host or ChimeraHost(), log
        self._run, self._clock = run, clock
        self._spawn = spawn or (lambda fn: threading.Thread(target=fn, name="rbx-gen-choir", daemon=True).start())
        self._lock = threading.Lock()
        self._title, self._turn = "", None
        self._quit = threading.Event()  # песню бросают

    # ── готовое ──
    def shelf(self, singer: str = "") -> List[Dict[str, Any]]:
        """Готовые хоры этой версии раскладки, файл которых на диске; давно не петые — первыми. ``singer`` — те, где
        солирует этот зверь; рэп хором — не песня, на полке его нет."""
        library = self._library()
        if library is None:
            return []
        rows = library.list_tracks(tag=self.kind, limit=SHELF_ROWS).get("tracks", ())
        ready = [row for row in rows
                 if row.get("kind") == self.kind and str(row.get("request_key") or "").endswith(self.version_mark)
                 and performer(row) == singer and (library.root_dir / str(row["id"]) / "track.mp3").exists()]
        return sorted(ready, key=lambda row: str(row.get("last_played_at") or ""))

    def named(self, names: Sequence[str], singer: str = "") -> Optional[Dict[str, Any]]:
        """Готовый хор под одним из названий, в любом падеже: «инспектора гаджета» — тот же «инспектор гаджет»."""
        shelf = [(row, {name_key(tag) for tag in row["tags"] if tag != self.kind}) for row in self.shelf(singer)]
        return next((row for key in map(name_key, names) if key for row, known in shelf if key in known), None)

    def ready(self, piece: ChoirPiece) -> Optional[Dict[str, Any]]:
        """Готовый хор этих нот или другой записи того же произведения."""
        shelf = self.shelf(piece.singer)
        same = next((row for row in shelf if row["request_key"] == piece.request_key), None)
        return same or next((row for row in shelf if piece.work and row.get("work_id") == piece.work), None)

    def fresh(self) -> Optional[Dict[str, Any]]:
        """Хор, которого давно не было; не понравившиеся человеку — мимо."""
        return next((row for row in self.shelf() if int(row.get("rating") or 0) >= 0), None)

    def last(self) -> Optional[Dict[str, Any]]:
        """Хор, который звучал последним."""
        return next((row for row in reversed(self.shelf()) if row.get("last_played_at")), None)

    # ── заказ ──
    def refusal(self) -> str:
        """Почему новую песню не спеть; пустая строка — можно."""
        return "no_library" if self._library() is None else self._host.refusal()

    def busy(self) -> str:
        """Название песни, которая раскладывается сейчас; ничего — пусто."""
        return self._title

    def abandon(self) -> bool:
        """Бросить песню, которую больше не ждут: голоса нужны другой. ``False`` — ещё не освободились."""
        self._quit.set()
        ends = self._clock() + ABANDON_WAIT_S
        while self._title and self._clock() < ends:
            time.sleep(POLL_S / 4)
        return not self._title

    def ordered_in(self, turn: Optional[str]) -> bool:
        """Идущий заказ сделал этот же ход: модель зовёт тул дважды."""
        return bool(self._title and turn and turn == self._turn)

    def make(self, piece: ChoirPiece) -> ChoirTrack:
        """Спеть и положить в библиотеку."""
        library, started = self._library(), self._clock()
        with tempfile.TemporaryDirectory(prefix="choir_order_") as folder:
            out = Path(folder) / "choir.mp3"
            answer = self._render(piece, Path(folder) / "order.json", out)
            if not answer.get("ok"):
                self._log().warning(f"⚠️ [{self.kind}] «{piece.title}» {piece.source_id} не спет: "
                                    f"{answer.get('error')}")
                return ChoirTrack(title=piece.title, reason="render")
            saved = library.save_track(
                out.read_bytes(), prompt=piece.title, title=piece.track_title, kind=self.kind, gen_provider=PROVIDER,
                request_key=piece.request_key, work_id=piece.work, tags=[self.kind, *piece.names], sample_rate=48000,
                duration_ms=int(float(answer["seconds"]) * 1000), bpm_nominal=int(answer["bpm"]),
                lyrics=piece.lyrics)
            if saved.get("success"):
                self.keep(Path(folder), Path(str(saved["path"])))
        if not saved.get("success"):
            self._log().warning(f"⚠️ [{self.kind}] «{piece.title}» не сохранён: {saved.get('error')}")
            return ChoirTrack(title=piece.title, reason="no_track")
        track_id = str(saved["id"])
        library.generated.note(track_id)  # «этот трек» (#4216): сделанный сейчас
        enforce_quota(library, protect=[track_id])
        self._log().info(f"🎶 [{self.kind}] «{piece.title}» {piece.source_id}: {answer['seconds']} с песни за "
                         f"{self._clock() - started:.0f} с ({answer.get('voices')} партий, {answer.get('spent')}, "
                         f"рингтонов темы {len(piece.theme)}, слова партитуры: {'да' if answer.get('words') else 'нет'}, "
                         f"гость: {getattr(piece, 'guest', '') or 'нет'})"
                         f" → {track_id}")
        return ChoirTrack(track_id, piece.title)

    def keep(self, folder: Path, mp3: Path) -> None:
        """Что ещё из папки заказа положить рядом с записью ``mp3``: губы под пение (:mod:`.choir_lips`)."""
        lips = folder / LIPS_FILE
        if lips.is_file():
            shutil.copyfile(lips, mp3.with_name(LIPS_FILE))

    def _render(self, piece: ChoirPiece, order: Path, out: Path) -> Dict[str, Any]:
        order.write_text(json.dumps(piece.order(out), ensure_ascii=False), encoding="utf-8")
        try:
            done = self._run([sys.executable, "-m", RENDER_MODULE, str(order)], timeout=RENDER_TIMEOUT_S,
                             stop=self._quit)
        except (OSError, subprocess.SubprocessError) as exc:
            return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        return render_answer(done.stdout, done.stderr)

    def launch(self, title: str, source: Callable[[], Optional[ChoirPiece]], turn: Optional[str],
               done: Callable[[ChoirTrack], None]) -> bool:
        """:meth:`make` в фоне, ``done`` — с итогом; ``False`` — готовится другая песня. ``source`` — что петь,
        зовётся в том же фоне: слова новой песни сочиняются секунды; ``None`` — слов нет."""
        with self._lock:
            if self._title:
                return False
            self._title, self._turn = title, turn
            self._quit.clear()

        def run() -> None:
            try:
                piece = source()
                made = self.make(piece) if piece is not None else ChoirTrack(title=title, reason="words")
            except Exception as exc:  # noqa: BLE001 — сбой не роняет ноду, но и не молчит
                self._log().error(f"❌ [{self.kind}] «{title}»: {type(exc).__name__}: {exc}")
                made = ChoirTrack(title=title, reason="internal")
            finally:
                self._title = ""
            done(made)

        self._spawn(run)
        return True


__all__ = ["ChoirMaker", "ChoirPiece", "ChoirTrack", "KIND", "RAP", "VERSION", "name_key", "performer",
           "render_answer"]
