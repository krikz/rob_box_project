"""Хор и битбокс (#5542): заказ → готовый mp3. Отдельный процесс с низким приоритетом: ноду и звук робота не держит.

    python3 -m rob_box_mcp_tools.engine.gen.choir_render заказ.json

Заказ — JSON: ``title``; ноты — ``record`` (запись каталога рингтонов) или ``score`` (файл партитуры библиотеки), а у
новой песни ``words`` (слова: ``arrange.new_song.SongText``), ``seed`` — зерно мелодии и, если просили, ``under`` — ноты
известной мелодии, на которую лягут слова; у народной ``folk`` — её слова (:class:`.folk_words.FolkSong`); ``out`` —
куда писать mp3; необязательные ``genres``, ``style``, ``seconds`` (сколько петь), ``threads``. ``singer`` — зверь
вместо солиста, ``guest`` — зверь, который споёт вступление и проигрыш, а в рэпе подаст голос между куплетами;
``rap`` — слова ``words`` читают хором.
Битбоксу ноты не нужны, вместо них ``beatbox``: ``style``, ``seed`` и ``seconds`` номера или ``loop`` — петля под рэп;
ей ещё ``wav`` — тот же звук для деки, такты ровно, без долей, которые прибавляет mp3.
Рядом с mp3 — губы под пение (:mod:`.choir_lips`).
Ответ — одна строка JSON в stdout: длина, темп, стиль, спеты ли слова партитуры, сколько записей спето и сколько
секунд заняла каждая ступень.

Ноты заказа читает :mod:`.choir_notes`, раскладывает на голоса ядро (``rob_box_music.arrange``), поёт движок Химеры,
сводит :mod:`.choir_mix`. Слова под нотами партитуры читает тоже движок: слоги у него уже со звуками и ударениями.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence

import numpy as np

from rob_box_music import knowledge as kn
from rob_box_music.arrange.beatbox import ROUTINE_SECONDS, rap_loop, routine
from rob_box_music.arrange.choir import ChoirPlan
from rob_box_music.arrange.choir_form import sing_form
from rob_box_music.arrange.choir_parts import arrange_choir, choir_style
from rob_box_music.arrange.creatures import led_by, with_call, with_guest
from rob_box_music.arrange.rap_crew import crew_rap
from rob_box_music.arrange.score_words import worded
from rob_box_music.render.chimera import VoiceJob, plan_jobs

from ...chimera_host.invoke import FAST, ChimeraHost
from .choir_lips import LIPS_FILE, choir_vowels
from .choir_mix import RATE, first_bar_s, mix_choir, mix_loop
from .choir_notes import order_song, order_text, song_form
from .folk_form import folk_form, tolled
from .folk_words import FolkSong, laid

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


def line_syllables(engine: str, line: str) -> List[Dict[str, Any]]:
    """Слоги строки со звуками и ударениями — ответ движка."""
    done = subprocess.run([engine, "syllables", line], stdin=subprocess.DEVNULL, capture_output=True,
                          timeout=SYLLABLES_TIMEOUT_S, check=False)
    if done.returncode:
        raise ChoirFailed(f"движок не разобрал строку: {done.stderr.decode('utf-8', 'replace').strip()[-200:]}")
    return json.loads(done.stdout.decode("utf-8"))


def song_plan(order: Mapping[str, Any], engine: str) -> ChoirPlan:
    """Новая песня: слоги её строк знает движок, остальное — :func:`.choir_notes.song_form`."""
    syllables = {line: line_syllables(engine, line) for line in order_text(order).lines}
    return sing_form(song_form(order, syllables), style=str(order.get("style") or SONG_STYLE))


def rap_plan(order: Mapping[str, Any], engine: str) -> ChoirPlan:
    """Рэп хором: куплеты и припев из слов заказа, их слоги знает движок."""
    text = order_text(order)
    verse, second, chorus = ([line_syllables(engine, line) for line in part]
                             for part in (text.verse, text.second, text.chorus))
    return crew_rap((verse, second), chorus, seed=int(order.get("seed") or 0))


def folk_plan(order: Mapping[str, Any], engine: str) -> Optional[ChoirPlan]:
    """Народная песня с её словами; слова на эту мелодию не ложатся — ``None``: её споют без них."""
    song = FolkSong(**order["folk"])
    told = laid(order_song(order), song)
    if told is None:
        return None
    sung = worded(told.song, lambda text: line_syllables(engine, text))
    if not sung.words:
        return None
    plan = sing_form(folk_form(replace(told, song=sung), song), style=song.style)
    return tolled(plan) if song.bell else plan


def beatbox_plan(asked: Mapping[str, Any]) -> ChoirPlan:
    """Номер битбокса или петля под рэп."""
    style, seed = str(asked["style"]), int(asked.get("seed") or 0)
    try:
        if asked.get("loop"):
            return rap_loop(style, seed)
        return routine(style, float(asked.get("seconds") or ROUTINE_SECONDS), seed)
    except ValueError as exc:
        raise ChoirFailed(str(exc)) from exc


def order_plan(order: Mapping[str, Any], engine: str = "") -> ChoirPlan:
    """Раскладка песни на голоса, со зверем, если его звали; мелодии нет — :class:`ChoirFailed`."""
    plan, guest = people_plan(order, engine), str(order.get("guest") or "")
    if order.get("singer"):
        return led_by(plan, str(order["singer"]))
    if not guest:
        return plan
    return with_call(plan, guest) if order.get("rap") else with_guest(plan, guest)


def people_plan(order: Mapping[str, Any], engine: str) -> ChoirPlan:
    """Та же раскладка без зверей."""
    if order.get("beatbox"):
        return beatbox_plan(order["beatbox"])
    if order.get("words"):
        return rap_plan(order, engine) if order.get("rap") else song_plan(order, engine)
    folk = folk_plan(order, engine) if order.get("folk") else None
    if folk is not None:
        return folk
    song = worded(order_song(order), lambda text: line_syllables(engine, text))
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


def write_deck_wav(sound: np.ndarray, out: Path) -> None:
    """Петля → wav деки (:data:`kn.SC_SERVER_RATE_HZ`, стерео): ровно её такты. Частота меняется по кругу, иначе у
    фильтра на краях не хватит звука и на стыке будет провал."""
    from scipy.io import wavfile
    from scipy.signal import resample_poly

    down = RATE // kn.SC_SERVER_RATE_HZ
    edge = RATE // 10 // down * down
    around = np.concatenate([sound[-edge:], sound, sound[:edge]])
    low = resample_poly(around, 1, down, axis=0)[edge // down: (edge + len(sound)) // down]
    wavfile.write(out, kn.SC_SERVER_RATE_HZ, (np.clip(low, -1, 1) * 32767).astype(np.int16))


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
        sound = (mix_loop if order.get("wav") else mix_choir)(plan, take)
    marks.append(clock())
    out = Path(str(order["out"]))
    encode_mp3(sound, out)
    if plan.voices:
        out.with_name(LIPS_FILE).write_text(choir_vowels(plan, first_bar_s(plan), len(sound) / RATE), encoding="ascii")
    if order.get("wav"):
        write_deck_wav(sound, Path(str(order["wav"])))
    marks.append(clock())
    spent = {name: round(after - before, 1)
             for name, before, after in zip(("plan", "sing", "mix", "encode"), marks, marks[1:])}
    return {"ok": True, "seconds": round(len(sound) / RATE, 1), "bpm": round(plan.song.bpm), "bars": plan.bars,
            "voices": len(plan.voices), "words": bool(plan.song.words or order.get("folk") and plan.under_lead),
            "jobs": len(jobs), "spent": spent}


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


__all__ = ["ChoirFailed", "SECONDS", "THREADS", "beatbox_plan", "encode_mp3", "line_syllables", "order_plan",
           "people_plan", "rap_plan", "read_take", "render_order", "sing", "song_plan", "write_deck_wav"]
