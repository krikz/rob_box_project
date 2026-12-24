"""Что студия видит и слышит в файле Шифу: кадры — моделью студии, речь — локальным whisper (разбор 20.12).

Шифу 20.12 спросил, может ли студия сама разобрать присланное видео. Может, с оговорками (проба на двух роликах):
  * кадры: модель студии (MiniMax, картинка в сообщении) по листу кадров говорит, что видно и есть ли люди. Что из
    видимого — лицо робота, она не знает: на ролике с рэпом светодиодные глаза и рот назвала подсветкой. В текст
    поста описание кадров НЕ идёт — живая проба: модель стала пересказывать обстановку («раскрытый чёрный
    ноутбук…»). Его видит Шифу в индикаторе, ответчик — в заявке, проверка людей — в пометке черновика;
  * речь: faster-whisper (модель base из кэша Hermes, CPU) в окружении Hermes, отдельным процессом. Приветствие
    робота разобрал с одной ошибкой в слове, рэп — в кашу («бум-бум…»). Берём только уверенные отрезки;
  * люди в кадре — Шифу сразу видит предупреждение; решает он (правило канала).
Нет сети, ключа, ffmpeg или whisper — пост собирается, как раньше, без этого. ``STUDIO_FILE_LOOK=0`` выключает разбор.

Агенту студии (``describe``, разбор 24.12) нужно другое: где в записи говорят и где звучит. Он режет по времени, а сам
не видит и не слышит — из десяти видео с хором робота он взял первые попавшиеся 11 секунд и подложил чужую музыку.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
from array import array
from pathlib import Path
from typing import Optional

import channel_lib as lib

SHEET_FRAMES = 12  # кадров на листе: 4×3
SHEET_TILE = "4x3"
SHEET_WIDTH = 320  # px одного кадра
PHOTO_WIDTH = 1280  # px: фото уходит модели уменьшенным
LISTEN_SECONDS = 90  # дальше речь не слушаем: на CPU это секунды на секунду ролика
# Уверенность whisper по отрезку. Проба 20.12: речь робота — avg_logprob −0.40, no_speech 0.03; рэп — −0.73 и 0.41.
LOGPROB_MIN = -0.6
NO_SPEECH_MAX = 0.3
HERMES_PYTHON = Path.home() / ".hermes" / "hermes-agent" / "venv" / "bin" / "python"
WHISPER_PYTHON = Path(os.environ.get("STUDIO_WHISPER_PYTHON", str(HERMES_PYTHON)))
WHISPER_MODEL = os.environ.get("STUDIO_WHISPER_MODEL", "base")
PEOPLE = {"да": True, "нет": False}
SEEN_CHARS = 400
SPEECH_CHARS = 300
NO_SHEET = "кадры не разобрал: лист кадров не собрался"

# --- разбор для агента (describe)
MOTION_EXT = (*sorted(lib.VIDEO_EXT), ".mov", ".m4v", ".mkv", ".webm")
AUDIO_EXT = (".mp3", ".m4a", ".ogg", ".oga", ".wav", ".flac", ".opus")
KINDS = {"видео": MOTION_EXT, "фото": (*sorted(lib.PHOTO_EXT), *sorted(lib.ANIMATION_EXT)), "звук": AUDIO_EXT}
HEARD_SECONDS = 180  # слушаем дольше, чем для текста поста: агент ищет место, а не цитату
# Проба 24.12 на записях из мастерской: просьбы и ответы робота — от −0.42 до −0.62, no_speech до 0.08; выдуманный
# whisper повтор под музыку — no_speech 0.55. Агент знает, что слова могут быть неверны, поэтому порог мягче.
HEARD_LOGPROB = -0.8
RATE = 8000  # Гц: громкости по секундам хватает
FULL_SCALE = 32768
QUIET_DB = 12  # дБ ниже громких мест записи — уже не «звучит»
SILENCE_DB = -55  # дБ от полной шкалы: тише — тишина, даже если громче в записи ничего нет
PEAK_SECONDS = 10
SPANS_SHOWN = 8

LOOK_PROMPT = (
    "Это {what}. Опиши, что видно, — для автора поста, который сам знает, что снимал. Верни СТРОГО JSON без "
    "пояснений:\n"
    '{{"seen": "2–3 коротких предложения: что в кадре и что меняется. Только видимое: цвета, формы, предметы, '
    "движение. Не угадывай, что это за устройство и для чего предметы; чисел и счёта кадров не пиши.\", "
    '"people": "да, нет или не ясно — есть ли в кадре люди или части людей (лицо, руки)", '
    '"screen_text": "текст, который читается на экранах и табличках, или пустая строка"}}'
)

# Скрипт для окружения Hermes: там стоит faster-whisper и лежит модель. Печатает JSON отрезков.
WHISPER_SCRIPT = """
import json, sys
from faster_whisper import WhisperModel
path, name, limit = sys.argv[1], sys.argv[2], float(sys.argv[3])
model = WhisperModel(name, device="cpu", compute_type="int8")
segments, _info = model.transcribe(path, language="ru", vad_filter=True)
found = []
for segment in segments:
    if segment.start > limit:
        break
    found.append({"text": segment.text, "avg_logprob": segment.avg_logprob,
                  "no_speech_prob": segment.no_speech_prob, "start": segment.start, "end": segment.end})
print(json.dumps(found, ensure_ascii=False))
"""


def enabled() -> bool:
    return os.environ.get("STUDIO_FILE_LOOK", "1") != "0"


def _run(cmd: list, timeout: int, env: Optional[dict] = None) -> Optional[subprocess.CompletedProcess]:
    try:
        return subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL, env=env
        )
    except (OSError, subprocess.SubprocessError):
        return None


def kind(path: Path) -> str:
    """Что за файл: «видео», «фото», «звук»; пусто — разбирать нечего (PDF, скан, архив)."""
    return next((name for name, known in KINDS.items() if Path(path).suffix.lower() in known), "")


def sheet(path: Path, out_dir: Path) -> Optional[Path]:
    """Лист кадров: у видео — 12 кадров через равные промежутки, у фото — само фото, уменьшенное. None — не вышло."""
    path = Path(path)
    out_dir.mkdir(parents=True, exist_ok=True)
    dest = out_dir / f"{path.stem}.sheet.jpg"
    if path.suffix.lower() in MOTION_EXT:
        seconds = lib.video_meta(path).get("duration") or 0
        if not seconds:
            return None
        rate = SHEET_FRAMES / max(float(seconds), 1.0)
        scale = f"fps={rate:.4f},scale={SHEET_WIDTH}:-2,tile={SHEET_TILE}"
    else:
        scale = f"scale='min({PHOTO_WIDTH},iw)':-2"
    cmd = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-y", "-i", str(path)]
    done = _run(cmd + ["-vf", scale, "-frames:v", "1", "-q:v", "4", str(dest)], timeout=60)
    if done is None or done.returncode != 0 or not dest.is_file() or dest.stat().st_size == 0:
        return None
    return dest


def look(picture: Path, video: bool, call=None) -> dict:
    """Что видно на листе кадров (или на фото) — моделью студии. {"seen", "people", "screen_text"} или {"error"}."""
    if call is None:
        import studio_text

        call = studio_text.call_minimax
    what = (
        f"лист из {SHEET_FRAMES} кадров одного ролика, по порядку слева направо и сверху вниз"
        if video
        else "фотография"
    )
    answer = call(LOOK_PROMPT.format(what=what), image=Path(picture).read_bytes())
    if answer.get("error"):
        return {"error": f"модель не описала кадры: {answer['error']}"[:200]}
    seen = " ".join(str(answer.get("seen") or "").split())[:SEEN_CHARS]
    if not seen:
        return {"error": "модель не описала кадры: пустой ответ"}
    people = PEOPLE.get(str(answer.get("people") or "").strip().lower().rstrip("."))
    screen = " ".join(str(answer.get("screen_text") or "").split())[:120]
    return {"seen": seen, "people": people, "screen_text": screen}


def listen(path: Path, run=None) -> dict:
    """Речь в ролике: уверенно распознанные отрезки. {"speech", "kept", "total"}; нет whisper или не видео — {}."""
    path = Path(path)
    if path.suffix.lower() not in lib.VIDEO_EXT or not WHISPER_PYTHON.is_file():
        return {}
    segments, reason = _segments(path, LISTEN_SECONDS, run)
    if reason:
        return {"error": reason}
    kept = [_words(item) for item in segments if _sure(item, LOGPROB_MIN)]
    return {"speech": " ".join(kept)[:SPEECH_CHARS], "kept": len(kept), "total": len(segments)}


def _segments(path: Path, seconds: int, run=None) -> tuple:
    """Отрезки whisper за первые ``seconds`` с и причина, если их нет."""
    env = dict(os.environ, HF_HUB_OFFLINE="1")  # модель — из кэша, в сеть не ходим
    cmd = [str(WHISPER_PYTHON), "-c", WHISPER_SCRIPT, str(path), WHISPER_MODEL, str(seconds)]
    done = (run or _run)(cmd, 180, env)
    if done is None or done.returncode != 0:
        lines = (done.stderr or "").strip().splitlines() if done is not None else []
        return [], f"речь не распознал: {lines[-1] if lines else 'whisper не запустился'}"[:200]
    try:
        return json.loads(done.stdout or "[]"), ""
    except ValueError:
        return [], "речь не распознал: ответ whisper не JSON"


def _words(item: dict) -> str:
    return " ".join(str(item.get("text") or "").split())


def _sure(item: dict, logprob: float) -> bool:
    """Отрезок распознан уверенно: это речь, а не музыка, и в ней хотя бы два слова."""
    return (
        float(item.get("avg_logprob") or -9) >= logprob
        and float(item.get("no_speech_prob") or 1) <= NO_SPEECH_MAX
        and len(_words(item).split()) >= 2
    )


def analyze(path: Path, out_dir: Path, call=None, run=None) -> dict:
    """Кадры и речь файла Шифу. Любая часть может не выйти — тогда её нет, а причина в ``errors``."""
    if not enabled():
        return {}
    path = Path(path)
    result: dict = {"errors": []}
    _see(result, path, out_dir, call)
    heard = listen(path, run=run)
    if heard.get("error"):
        result["errors"].append(heard["error"])
    elif heard:
        result.update(speech=heard["speech"], speech_parts=[heard["kept"], heard["total"]])
    return result


def _see(result: dict, path: Path, out_dir: Path, call) -> None:
    """Кадры — в разбор: что видно, есть ли люди, текст на экранах; не вышло — причина в ``errors``."""
    picture = sheet(path, out_dir)
    seen = {"error": NO_SHEET} if picture is None else look(picture, path.suffix.lower() in MOTION_EXT, call=call)
    if seen.get("error"):
        result["errors"].append(seen["error"])
    else:
        result.update(seen)


# --------------------------------------------------------------------------- для агента студии


def describe(path: Path, out_dir: Path, call=None, run=None) -> dict:
    """Файл Шифу для задачи агента: размеры, кадры, речь со временем, где звучит и где громче всего.

    Удачный разбор остаётся рядом с листом кадров: вторая попытка с той же пачкой не ждёт и модель не тратит."""
    path = Path(path)
    size, known = path.stat().st_size, out_dir / f"{path.stem}.json"
    try:
        kept = json.loads(known.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        kept = {}
    if kept.get("bytes") == size:
        return kept
    result = {"what": kind(path), "bytes": size, "errors": []}
    if result["what"] != "звук":
        _see(result, path, out_dir, call)
    if result["what"] != "фото":
        _hear(result, path, run)
    if not result["errors"]:
        out_dir.mkdir(parents=True, exist_ok=True)
        known.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
    return result


def _hear(result: dict, path: Path, run) -> None:
    """Длительность, громкость по времени и речь — в разбор. Запись без звука — ``sound: False``."""
    meta, levels = lib.video_meta(path) if result["what"] == "видео" else {}, _levels(path)
    result.update(
        seconds=float(meta.get("duration") or len(levels)), size=[meta.get("width"), meta.get("height")],
        sound=bool(levels) and max(levels) > SILENCE_DB,
    )  # fmt: skip
    if not result["sound"]:
        return
    result.update(loud=_loud(levels), peak=_peak(levels))
    if not WHISPER_PYTHON.is_file():
        result["errors"].append("речь не распознал: whisper не установлен")
        return
    segments, reason = _segments(path, HEARD_SECONDS, run)
    if reason:
        result["errors"].append(reason)
    sure = [item for item in segments if _sure(item, HEARD_LOGPROB)]
    result["speech"] = [[item.get("start") or 0.0, item.get("end") or 0.0, _words(item)] for item in sure]


def _levels(path: Path) -> list:
    """Громкость записи по секундам, дБ от полной шкалы. Пусто — звуковой дорожки нет."""
    cmd = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-i", str(path)]
    cmd += ["-vn", "-ac", "1", "-ar", str(RATE), "-f", "s16le", "-"]
    try:
        done = subprocess.run(cmd, capture_output=True, timeout=120, stdin=subprocess.DEVNULL)
    except (OSError, subprocess.SubprocessError):
        return []
    samples = array("h")
    samples.frombytes(done.stdout[: len(done.stdout) // samples.itemsize * samples.itemsize])
    seconds = [samples[start : start + RATE] for start in range(0, len(samples), RATE)]
    if len(seconds) > 1 and len(seconds[-1]) < RATE // 2:
        seconds.pop()  # обрывок последней секунды
    return [_decibels(second) for second in seconds]


def _decibels(samples: array) -> float:
    power = sum(value * value for value in samples) / len(samples)
    return round(10 * math.log10(max(power, 1.0) / FULL_SCALE**2), 1)


def _loud(levels: list) -> list:
    """Где запись звучит: [начало, конец] в секундах. Порог — от громких мест самой записи, паузы до 1 с не рвут."""
    floor = max(SILENCE_DB, sorted(levels)[int(0.9 * (len(levels) - 1))] - QUIET_DB)
    spans: list = []
    for second, level in enumerate(levels):
        if level < floor:
            continue
        if spans and second - spans[-1][1] <= 1:
            spans[-1][1] = second + 1
        else:
            spans.append([second, second + 1])
    return spans


def _peak(levels: list) -> list:
    """Самые громкие ``PEAK_SECONDS`` секунд подряд."""
    width = min(PEAK_SECONDS, len(levels))
    start = max(range(len(levels) - width + 1), key=lambda at: sum(levels[at : at + width]))
    return [start, start + width]


def told(result: dict) -> list:
    """Разбор ``describe`` строками для задачи агента; что угадала модель, помечено."""
    if not result:
        return []
    lines = [", ".join(_facts(result))]
    if result.get("seen"):
        people = {True: "Видны люди", False: "Людей не видно"}.get(result.get("people"), "Есть ли люди — не ясно")
        screen = f"; на экранах читается «{result['screen_text']}»" if result.get("screen_text") else ""
        seen = result["seen"].rstrip(" .")
        lines.append(f"на кадрах (описала модель, может ошибаться): {seen}. {people}{screen}")
    if result.get("speech"):
        said = "; ".join(f"{_clock(start)}–{_clock(end)} с «{text}»" for start, end, text in result["speech"])
        lines.append(f"речь (распознана автоматически, слова могут быть неверны): {_clip(said, 700)}")
    if result.get("robot"):  # studio_robot_log.attach
        events = "; ".join(f"{start}–{end} с {what}" for start, end, what in result["robot"])
        lines.append(f"по журналу робота (слова и названия точные, время ±2 с): {_clip(events, 900)}")
    if result.get("loud"):
        spans = sorted(sorted(result["loud"], key=lambda span: span[0] - span[1])[:SPANS_SHOWN])
        heard = ", ".join(f"{start}–{end}" for start, end in spans)
        lines.append(f"звучит: {heard} с; громче всего {result['peak'][0]}–{result['peak'][1]} с")
    return lines + result["errors"]


def _facts(result: dict) -> list:
    """«видео 77 с», «480×852», «со звуком» — без догадок."""
    seconds, size = result.get("seconds"), result.get("size") or [None]
    facts = [f"{result['what']} {_clock(seconds)} с" if seconds else result["what"]]
    if all(size):
        facts.append(f"{size[0]}×{size[1]}")
    if result["what"] == "видео":
        facts.append("со звуком" if result.get("sound") else "без звука")
    return facts


def _clock(seconds: float) -> str:
    """Секунды для окна клипа: с десятыми, целые — без них."""
    return f"{round(float(seconds), 1):g}"


# --------------------------------------------------------------------------- для поста по одному файлу


def watch(path: Path, progress, out_dir: Path) -> dict:
    """Разбор с индикатором: шаг «Смотрю кадры и слушаю звук» и его итог. Разбор выключен — шага нет, пусто."""
    if not enabled():
        return {}
    progress.step("Смотрю кадры и слушаю звук")
    result = analyze(path, out_dir)
    progress.note(f"Смотрю кадры и слушаю звук: {summary(result)}")
    return result


PEOPLE_LINES = {
    True: "Модель видит в кадре людей — проверь до публикации",
    False: "Людей в кадре модель не видит, но глянь сам до публикации",
}


def people_line(result: dict, default: str = "Людей на кадре проверь до публикации") -> str:
    """Последняя строка индикатора о людях в кадре: мнение модели, если оно есть; решает Шифу."""
    return PEOPLE_LINES.get(result.get("people"), default)


def kept(result: dict) -> dict:
    """Что из разбора хранится в записи черновика и в заявке: для ответчика («что там на видео?»)."""
    return {key: result.get(key) for key in ("seen", "people", "speech") if key in result}


def summary(result: dict) -> str:
    """Строка индикатора: что увидел и услышал. Шифу видит её до текста поста."""
    parts = []
    if result.get("seen"):
        people = {True: "есть люди — проверь до публикации", False: "людей нет"}
        parts.append(f"на кадрах: {_clip(result['seen'], 200)}")
        parts.append(people.get(result.get("people"), "люди — не ясно"))
    if "speech" in result:
        parts.append(f"слышу: «{_clip(result['speech'], 90)}»" if result["speech"] else "речи не разобрал")
    parts += result.get("errors") or []
    return "; ".join(parts) or "разбор выключен"


def _clip(text: str, limit: int) -> str:
    text = " ".join((text or "").split())
    return text if len(text) <= limit else text[: limit - 1].rsplit(" ", 1)[0] + "…"


def evidence(result: dict) -> list:
    """Строка факта о файле для текста поста: что слышно — с пометкой, насколько этому верить.

    Описание кадров сюда не идёт (см. шапку модуля): текст писался бы про стол и ноутбук, а не про то, что показал Шифу.
    """
    lines = []
    if result.get("speech"):
        lines.append(
            f"Речь в ролике (распознано автоматически, отдельные слова могут быть неверны): «{result['speech']}»"
        )
    return lines


def privacy_note(result: dict) -> str:
    """Пометка о людях для записи черновика: мнение модели — подсказка, решает Шифу."""
    if result.get("people") is True:
        return "модель студии видит в кадре людей: проверить до публикации (лица мастерской — только с согласия)"
    if result.get("people") is False:
        return "людей в кадре модель студии не видит; до публикации всё равно глянуть самому"
    return ""
