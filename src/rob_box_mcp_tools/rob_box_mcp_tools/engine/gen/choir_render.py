"""Хор по нотам (#5542): заказ → готовый mp3. Отдельный процесс с низким приоритетом: ноду и звук робота не держит.

    python3 -m rob_box_mcp_tools.engine.gen.choir_render заказ.json

Заказ — JSON: ``title``; ноты — ``record`` (запись каталога рингтонов) или ``score`` (файл партитуры библиотеки), а у
новой песни ``words`` (слова: ``arrange.new_song.SongText``) и ``seed`` — зерно мелодии; ``out`` — куда писать mp3;
необязательные ``genres``, ``style``, ``seconds``, ``threads``. Ответ — одна строка JSON в stdout: длина, темп, стиль,
сколько записей спето и сколько секунд заняла каждая ступень.

Ноты раскладывает на голоса ядро (``rob_box_music.arrange``), поёт движок Химеры, сводит :mod:`.choir_mix`.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Sequence

import numpy as np

from rob_box_music.arrange.choir import ChoirPlan, ChoirSong, song_of_score, song_of_theme
from rob_box_music.arrange.choir_form import sing_form
from rob_box_music.arrange.choir_parts import arrange_choir, choir_style
from rob_box_music.arrange.new_song import SongText, new_form
from rob_box_music.material import from_json
from rob_box_music.render.chimera import VoiceJob, plan_jobs

from ...chimera_host.invoke import FAST, ChimeraHost
from .choir_mix import RATE, mix_choir

SECONDS = 45.0  # длина песни хора: слушают целиком, счёт — около 20 с
THREADS = 3  # одно ядро Pi остаётся звуку и речи
NICE = 19
JOB_TIMEOUT_S = 90.0  # одна партия поётся за секунды; дольше — движок завис
SYLLABLES_TIMEOUT_S = 10.0  # строка песни делится на слоги за миллисекунды
SONG_STYLE = "band"  # новая песня: солист, хор и битбокс
ENCODE_TIMEOUT_S = 60.0
BITRATE = "256k"
SHARED_MEMORY = "/dev/shm"  # записи голосов — десятки МБ на минуту: мимо SD-карты

Take = Callable[[VoiceJob], np.ndarray]


class ChoirFailed(RuntimeError):
    """Хор не собрался: причина — в тексте."""


def order_song(order: Mapping[str, Any]) -> ChoirSong:
    """Ноты заказа: рингтон каталога или партитура библиотеки."""
    if order.get("record"):
        from ..classic import song_material

        return song_of_theme(song_material(dict(order["record"]), str(order.get("title") or "")))
    if order.get("score"):
        return song_of_score(from_json(Path(str(order["score"])).read_text(encoding="utf-8")))
    raise ChoirFailed("в заказе нет ни рингтона, ни партитуры")


def line_syllables(engine: str, line: str) -> List[Dict[str, Any]]:
    """Слоги строки со звуками и ударениями — ответ движка."""
    done = subprocess.run([engine, "syllables", line], stdin=subprocess.DEVNULL, capture_output=True,
                          timeout=SYLLABLES_TIMEOUT_S, check=False)
    if done.returncode:
        raise ChoirFailed(f"движок не разобрал строку: {done.stderr.decode('utf-8', 'replace').strip()[-200:]}")
    return json.loads(done.stdout.decode("utf-8"))


def song_plan(order: Mapping[str, Any], engine: str) -> ChoirPlan:
    """Новая песня: слова из заказа, мелодия и гармония — из зерна."""
    text = SongText(**{name: tuple(value) if isinstance(value, list) else value
                       for name, value in order["words"].items()})
    form = new_form(text, {line: line_syllables(engine, line) for line in text.lines}, int(order.get("seed") or 0))
    return sing_form(form, style=str(order.get("style") or SONG_STYLE))


def order_plan(order: Mapping[str, Any], engine: str = "") -> ChoirPlan:
    """Раскладка песни на голоса; мелодии нет — :class:`ChoirFailed`."""
    if order.get("words"):
        return song_plan(order, engine)
    song = order_song(order)
    style = str(order.get("style") or "") or choir_style(str(order.get("genres") or ""), song.bpm)
    try:
        return arrange_choir(song, style=style, seconds=float(order.get("seconds") or SECONDS))
    except ValueError as exc:
        raise ChoirFailed(f"ноты не легли на голоса: {exc}") from exc


def job_weight(job: VoiceJob) -> int:
    """Насколько задание длинное: длинные — первыми, чтобы под конец не ждать одно."""
    return len(job.spec)


def sing(jobs: Sequence[VoiceJob], folder: Path, engine: str, threads: int) -> Take:
    """Спеть все задания движком в ``threads`` процессов; вернуть чтение записи по заданию."""
    def one(job: VoiceJob) -> None:
        if job.spec:
            (folder / f"{job.key}.json").write_text(job.spec, encoding="utf-8")
        done = subprocess.run([engine, *job.command(), FAST], cwd=folder, stdin=subprocess.DEVNULL, capture_output=True,
                              timeout=JOB_TIMEOUT_S, check=False)
        if done.returncode or not (folder / job.wav).is_file():
            tail = done.stderr.decode("utf-8", "replace").strip()[-200:]
            raise ChoirFailed(f"движок не спел {job.kind}: код {done.returncode}, {tail or 'без сообщения'}")

    with ThreadPoolExecutor(max_workers=max(1, threads)) as pool:
        list(pool.map(one, sorted(jobs, key=job_weight, reverse=True)))
    return lambda job: read_take(folder / job.wav)


def read_take(path: Path) -> np.ndarray:
    """Запись движка → моно float."""
    from scipy.io import wavfile

    rate, data = wavfile.read(path)
    if rate != RATE:
        raise ChoirFailed(f"движок отдал {rate} Гц вместо {RATE}")
    full = float(np.iinfo(data.dtype).max) if np.issubdtype(data.dtype, np.integer) else 1.0
    sound = data.astype(np.float64) / full
    return sound.mean(axis=1) if sound.ndim > 1 else sound


def encode_mp3(sound: np.ndarray, out: Path) -> None:
    """Стерео float → mp3 библиотеки генераций."""
    command = ["ffmpeg", "-y", "-loglevel", "error", "-f", "f32le", "-ar", str(RATE), "-ac", "2", "-i", "-",
               "-c:a", "libmp3lame", "-b:a", BITRATE, str(out)]
    done = subprocess.run(command, input=sound.astype("<f4").tobytes(), capture_output=True, timeout=ENCODE_TIMEOUT_S,
                          check=False)
    if done.returncode or not out.is_file():
        raise ChoirFailed(f"ffmpeg: {done.stderr.decode('utf-8', 'replace').strip()[-200:]}")


def render_order(order: Mapping[str, Any], *, engine: str = "", clock: Callable[[], float] = time.monotonic
                 ) -> Dict[str, Any]:
    """Весь путь заказа; ответ — факты записи и секунды по ступеням."""
    marks = [clock()]
    engine = engine or ChimeraHost().binary_path()
    plan = order_plan(order, engine)
    jobs = plan_jobs(plan)
    marks.append(clock())
    base = SHARED_MEMORY if os.path.isdir(SHARED_MEMORY) else None
    with tempfile.TemporaryDirectory(prefix="choir_", dir=base) as folder:
        take = sing(list(jobs.values()), Path(folder), engine, int(order.get("threads") or THREADS))
        marks.append(clock())
        sound = mix_choir(plan, take)
    marks.append(clock())
    encode_mp3(sound, Path(str(order["out"])))
    marks.append(clock())
    spent = {name: round(after - before, 1)
             for name, before, after in zip(("plan", "sing", "mix", "encode"), marks, marks[1:])}
    return {"ok": True, "seconds": round(len(sound) / RATE, 1), "bpm": round(plan.song.bpm), "bars": plan.bars,
            "voices": len(plan.voices), "jobs": len(jobs), "spent": spent}


def main(argv: List[str]) -> int:
    if hasattr(os, "nice"):
        os.nice(NICE)
    try:
        answer = render_order(json.loads(Path(argv[0]).read_text(encoding="utf-8")))
    except (ChoirFailed, OSError, KeyError, ValueError, subprocess.SubprocessError) as exc:
        answer = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
    print(json.dumps(answer, ensure_ascii=False), flush=True)
    return 0 if answer["ok"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))


__all__ = ["ChoirFailed", "SECONDS", "THREADS", "encode_mp3", "line_syllables", "order_plan", "order_song",
           "read_take", "render_order", "sing", "song_plan"]
