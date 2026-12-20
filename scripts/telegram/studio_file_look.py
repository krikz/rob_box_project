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
"""

from __future__ import annotations

import json
import os
import subprocess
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


def sheet(path: Path, out_dir: Path) -> Optional[Path]:
    """Лист кадров: у видео — 12 кадров через равные промежутки, у фото — само фото, уменьшенное. None — не вышло."""
    path = Path(path)
    out_dir.mkdir(parents=True, exist_ok=True)
    dest = out_dir / f"{path.stem}.sheet.jpg"
    if path.suffix.lower() in lib.VIDEO_EXT:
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
    run = run or _run
    env = dict(os.environ, HF_HUB_OFFLINE="1")  # модель — из кэша, в сеть не ходим
    done = run([str(WHISPER_PYTHON), "-c", WHISPER_SCRIPT, str(path), WHISPER_MODEL, str(LISTEN_SECONDS)], 180, env)
    if done is None or done.returncode != 0:
        lines = (done.stderr or "").strip().splitlines() if done is not None else []
        return {"error": f"речь не распознал: {lines[-1] if lines else 'whisper не запустился'}"[:200]}
    try:
        segments = json.loads(done.stdout or "[]")
    except ValueError:
        return {"error": "речь не распознал: ответ whisper не JSON"}
    kept = [
        " ".join(str(item.get("text") or "").split())
        for item in segments
        if float(item.get("avg_logprob") or -9) >= LOGPROB_MIN
        and float(item.get("no_speech_prob") or 1) <= NO_SPEECH_MAX
        and len(str(item.get("text") or "").split()) >= 2
    ]
    return {"speech": " ".join(kept)[:SPEECH_CHARS], "kept": len(kept), "total": len(segments)}


def analyze(path: Path, out_dir: Path, call=None, run=None) -> dict:
    """Кадры и речь файла Шифу. Любая часть может не выйти — тогда её нет, а причина в ``errors``."""
    if not enabled():
        return {}
    path = Path(path)
    result: dict = {"errors": []}
    picture = sheet(path, out_dir)
    if picture is None:
        result["errors"].append("кадры не разобрал: лист кадров не собрался")
    else:
        seen = look(picture, path.suffix.lower() in lib.VIDEO_EXT, call=call)
        if seen.get("error"):
            result["errors"].append(seen["error"])
        else:
            result.update(seen)
    heard = listen(path, run=run)
    if heard.get("error"):
        result["errors"].append(heard["error"])
    elif heard:
        result.update(speech=heard["speech"], speech_parts=[heard["kept"], heard["total"]])
    return result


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
