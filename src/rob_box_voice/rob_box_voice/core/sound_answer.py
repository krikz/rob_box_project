"""Режим «отвечай звуками» (ADR-0175 §1.2): вместо слов — крик зверя. Решение хода, не второй путь звука.

Набор криков — манифест (идентификатор → файл, версия, sha256) и файлы в ``sound_answer_clip_dir``. Код сопоставляет
реакцию с идентификатором и просит штатный ``play_sound`` (``/voice/sound/trigger`` → ``SoundEvent``). Файла нет —
робот отвечает словами.

Режим живёт в сессии разговора. «Стоп» рвёт текущий крик (штатный ``/voice/sound/stop``). «Отвечай словами»,
«обычным голосом», «хватит рычать» режим снимают до ответа, и ответ уже звучит словами. Ответ с числом, именем или
причиной ошибки звуком не подменяется. Крик — весь ответ: слов после него нет.
"""

from __future__ import annotations

import hashlib
import json
import os
import random
import unicodedata
import uuid
from dataclasses import dataclass
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

#: Имя параметра ноды: каталог файлов манифеста. Пустой — криков нет, робот отвечает словами.
CLIP_DIR_PARAM = "sound_answer_clip_dir"
#: Имя параметра: путь манифеста. Путь по умолчанию — файл пакета, не чужой каталог.
MANIFEST_PARAM = "sound_answer_manifest"
#: Просьба отвечать так или иначе: «отвечай …», «говори …». Все формы ниже закрытые, не регекс: сверка по словам.
_ANSWER = ("отвечай", "говори", "разговаривай")
_NOISES = (("звуками",), ("звуками", "животных"), ("животными", "звуками"), ("звуками", "зверей"))
_WORDS = (("словами",), ("голосом",), ("обычным", "голосом"), ("нормально",), ("по", "человечески"), ("как", "обычно"))
_ENOUGH = ("хватит", "перестань", "прекрати", "не")
_ROAR = (("звуков",), ("звуками",), ("рычать",), ("рычи",), ("трубить",), ("кричать",), ("кричи",))
#: Формы включения.
ENABLE_FORMS: Tuple[Tuple[str, ...], ...] = tuple((verb, *how) for verb in _ANSWER for how in _NOISES)
#: Формы снятия. На роботе 27.12.2026 «отвечай словами» режим не снимало: ответ «Хорошо, отвечаю словами» прозвучал
#: криком, и дальше робот кричал, пока не сказали «обычным голосом» (он уже команда ``set_voice``).
DISABLE_FORMS: Tuple[Tuple[str, ...], ...] = (
    ("обычным", "голосом"),
    ("верни", "обычный", "голос"),
    ("верни", "свой", "обычный", "голос"),
    *((verb, *how) for verb in _ANSWER for how in _WORDS),
    *((enough, *what) for enough in _ENOUGH for what in _ROAR),
    *((enough, verb, *how) for enough in _ENOUGH for verb in ("отвечать", "говорить", *_ANSWER) for how in _NOISES),
)
#: «Стоп» текущего клипа — те же ясные формы, что гасят звук, и ничего больше.
STOP_FORMS: Tuple[str, ...] = ("стоп", "стой", "хватит", "остановись", "отставить")
#: Число словами — тоже точный текст. Закрытый список, не регекс: цифра ловится отдельно, по знаку.
NUMBER_WORDS: Tuple[str, ...] = (
    "ноль",
    "один",
    "одна",
    "одно",
    "два",
    "две",
    "три",
    "четыре",
    "пять",
    "шесть",
    "семь",
    "восемь",
    "девять",
    "десять",
    "одиннадцать",
    "двенадцать",
    "тринадцать",
    "четырнадцать",
    "пятнадцать",
    "шестнадцать",
    "семнадцать",
    "восемнадцать",
    "девятнадцать",
    "двадцать",
    "тридцать",
    "сорок",
    "пятьдесят",
    "шестьдесят",
    "семьдесят",
    "восемьдесят",
    "девяносто",
    "сто",
    "двести",
    "триста",
    "четыреста",
    "пятьсот",
    "шестьсот",
    "семьсот",
    "восемьсот",
    "девятьсот",
    "тысяча",
    "тысячи",
    "тысяч",
    "миллион",
    "миллиона",
    "миллионов",
)
#: Служебные слова вокруг команды: «ну отвечай звуками пожалуйста».
_FILLER = frozenset(
    {
        "ну",
        "а",
        "и",
        "же",
        "пожалуйста",
        "давай",
        "мне",
        "ты",
        "вы",
        "робот",
        "сейчас",
        "теперь",
        "все",
        "ладно",
        "уже",
        "лучше",
        "просто",
        "опять",
        "снова",
    }
)
#: Слова причины ошибки: точный текст, звук его не подменяет.
_ERROR_FORMS = frozenset(
    {
        "ошибка",
        "ошибки",
        "ошибку",
        "ошибке",
        "ошибкой",
        "не",
        "вышло",
        "не удалось",
        "недоступен",
        "недоступна",
        "недоступно",
        "отказ",
        "отказано",
        "отказался",
        "сбой",
        "сбоя",
    }
)

#: С этих слов начинается согласие.
_AGREED = (("да",), ("хорошо",), ("конечно",), ("ладно",), ("готово",), ("договорились",), ("окей",))

_NUMBER_WORDS = frozenset(NUMBER_WORDS)


@dataclass(frozen=True)
class Clip:
    """Клип набора: идентификатор, имя файла, роль реакции."""

    clip_id: str
    file: str
    role: str


@dataclass(frozen=True)
class Manifest:
    """Опубликованный набор: версия, sha256 и клипы. Пустой набор — криков нет, робот отвечает словами."""

    version: str
    sha256: str
    clips: Tuple[Clip, ...]

    def by_id(self, clip_id: str) -> Optional[Clip]:
        return next((c for c in self.clips if c.clip_id == clip_id), None)

    def by_role(self, role: str) -> Tuple[Clip, ...]:
        return tuple(c for c in self.clips if c.role == role)


@dataclass(frozen=True)
class AnswerChoice:
    """Решение хода: клип вместо речи, либо точный текст, который звуком не подменяется."""

    clip_id: Optional[str]
    precise: bool
    reason: str


@dataclass(frozen=True)
class ModeOutcome:
    """Исход шага режима. Фразу лога строит код из этих полей, не из текста ответа.

    ``action`` — что сделал код: ``enabled`` / ``disabled`` / ``clip`` / ``no_clip``. ``clip_id`` пуст, когда клипа
    в этом шаге нет. ``reason`` — почему так вышло (``no_catalog``, ``precise``, ``no_file``, роль клипа).
    """

    action: str
    clip_id: str = ""
    reason: str = ""


#: Префикс строки лога. Один на все исходы: приёмка грепает его в ``docker logs``.
LOG_PREFIX = "🔇 [sound-answer]"
#: Фраза исхода по действию. Нет действия в таблице — фраза строится из причины.
_ACTION_LINES = {
    "enabled": "включён",
    "disabled": "снят",
}
#: Фраза исхода «клипа нет» по причине. Нет причины в таблице — причина пишется как есть.
_NO_CLIP_LINES = {
    "no_catalog": "клипа нет (каталог пуст)",
    "precise": "клипа нет (точный текст)",
}


def log_line(outcome: ModeOutcome) -> str:
    """Одна строка лога из исхода. Текст ответа модели сюда не входит — только поля результата."""
    if outcome.action in _ACTION_LINES:
        return f"{LOG_PREFIX} {_ACTION_LINES[outcome.action]}"
    if outcome.action == "clip":
        return f"{LOG_PREFIX} клип '{outcome.clip_id}'"
    if outcome.reason == "no_file":
        return f"{LOG_PREFIX} клипа нет (файла нет: '{outcome.clip_id}')"
    return f"{LOG_PREFIX} {_NO_CLIP_LINES.get(outcome.reason, 'клипа нет (' + outcome.reason + ')')}"


def default_manifest() -> str:
    """Манифест из пакета.

    Вне ROS-рантайма (тесты) — файл пакета рядом с модулем. Ноду звука за этим путём не
    импортируем: она на импорте требует ``audio_common_msgs``.
    """
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory("rob_box_voice"), "config", "sound_answer_manifest.json")
    except Exception:  # noqa: BLE001 — ament нет (тесты, хост без рантайма)
        return os.path.join(os.path.dirname(__file__), "..", "..", "config", "sound_answer_manifest.json")


def load_manifest(path: str) -> Manifest:
    """Прочитать манифест. Битый файл и чужая сумма — пустой набор, не выдуманные клипы."""
    try:
        with open(path, "r", encoding="utf-8") as handle:
            raw = handle.read()
        body = json.loads(raw)
    except (OSError, ValueError):
        return Manifest("", "", ())
    if not isinstance(body, dict):
        return Manifest("", "", ())
    clips = _clips(body.get("clips"))
    digest = str(body.get("sha256") or "")
    if digest and digest != hashlib.sha256(_canonical(clips).encode("utf-8")).hexdigest():
        return Manifest(str(body.get("version") or ""), digest, ())
    return Manifest(str(body.get("version") or ""), digest, clips)


def clip_path(clip_dir: str, clip: Clip) -> str:
    """Путь файла клипа в каталоге конфига. Каталог пуст — файла нет, и это не ошибка модуля."""
    return os.path.join(clip_dir, clip.file) if clip_dir else ""


def clip_file_ready(manifest_path: str, clip_dir: str, clip_id: str) -> bool:
    """Файл клипа лежит в каталоге конфига. Нет манифеста, файла или id — не готов, не выдуман."""
    clip = load_manifest(manifest_path).by_id(clip_id)
    return clip is not None and file_ready(clip_dir, clip)


def file_ready(clip_dir: str, clip: Clip) -> bool:
    """Файл клипа лежит там, куда указывает конфиг. Нет файла — играть нечего."""
    path = clip_path(clip_dir, clip)
    return bool(path) and os.path.isfile(path)


def classify(text: str) -> str:
    """Команда режима по словам реплики: ``enable`` / ``disable`` / ``stop`` / ``""``.

    Сверка по словам, не по регексу. Хвост из служебных слов команду не отменяет;
    чужое слово («отвечай звуками и спой») — уже не команда режима.
    """
    words = _words(text)
    if not words:
        return ""
    if _covered(words, ENABLE_FORMS):
        return "enable"
    if _covered(words, DISABLE_FORMS):
        return "disable"
    if len(words) == 1 and words[0] in STOP_FORMS:
        return "stop"
    return ""


def keeps_precise_text(text: str, known_names: Sequence[str] = ()) -> bool:
    """Ответ с числом, именем или причиной ошибки звуком не подменяется.

    Число — и цифра, и слово из закрытого списка (``NUMBER_WORDS``): «три метра» так же
    точны, как «3 метра». Имя сверяется по словам, не по подстроке.
    """
    words = _words(text)
    if any(any(ch.isdigit() for ch in word) for word in words):
        return True
    if any(word in _NUMBER_WORDS for word in words):
        return True
    if _error_reason(words):
        return True
    known = {_fold(name) for name in known_names if name}
    return any(word in known for word in words)


def choose(
    text: str,
    manifest: Manifest,
    known_names: Sequence[str] = (),
    ready: Callable[[Clip], bool] = lambda clip: True,
    last: Sequence[str] = (),
) -> AnswerChoice:
    """Короткая реакция из набора либо точный текст. Пустой набор — клипа нет, текст остаётся.

    На один ответ зверей несколько: звучит любой, чей файл готов (``ready``), но не тот, что в прошлый раз (``last``).
    """
    if keeps_precise_text(text, known_names):
        return AnswerChoice(None, True, "precise")
    if not manifest.clips:
        return AnswerChoice(None, False, "no_catalog")
    clips = manifest.by_role(_role(text))
    if not clips:
        return AnswerChoice(None, False, "no_clip")
    here = [clip for clip in clips if ready(clip)] or list(clips[:1])
    clip = random.choice([clip for clip in here if clip.clip_id not in last] or here)
    return AnswerChoice(clip.clip_id, False, clip.role)


def _clips(raw: object) -> Tuple[Clip, ...]:
    if not isinstance(raw, list):
        return ()
    clips = []
    for item in raw:
        if not isinstance(item, dict):
            continue
        clip_id, file, role = (str(item.get(key) or "").strip() for key in ("id", "file", "role"))
        if clip_id and file and role and _safe_file(file):
            clips.append(Clip(clip_id, file, role))
    return tuple(clips)


def _canonical(clips: Sequence[Clip]) -> str:
    rows = [{"id": c.clip_id, "file": c.file, "role": c.role} for c in clips]
    return json.dumps(rows, ensure_ascii=False, separators=(",", ":"), sort_keys=True)


def _safe_file(name: str) -> bool:
    """Имя файла клипа — один сегмент. Чужой путь из манифеста не принимается."""
    return name == os.path.basename(name) and ".." not in name


def _words(text: str) -> Tuple[str, ...]:
    folded = _fold(text)
    out = []
    token = []
    for char in folded:
        if char.isalnum() or char == "_":
            token.append(char)
        elif token:
            out.append("".join(token))
            token = []
    if token:
        out.append("".join(token))
    return tuple(out)


def _fold(text: str) -> str:
    return unicodedata.normalize("NFKC", text or "").lower().replace("ё", "е")


def _covered(words: Sequence[str], forms: Sequence[Sequence[str]]) -> bool:
    body = tuple(word for word in words if word not in _FILLER)
    return any(body == tuple(form) for form in forms)


def _error_reason(words: Sequence[str]) -> bool:
    if any(word in _ERROR_FORMS for word in words):
        return True
    pairs = zip(words, words[1:])
    return any(f"{left} {right}" in _ERROR_FORMS for left, right in pairs)


def _role(text: str) -> str:
    """Что это за ответ. Восклицательный знак — удивление, но «Хорошо!» и «Нет!» остаются согласием и отказом."""
    words = _words(text)
    said = set(words)
    if said & {"привет", "здравствуй", "здравствуйте"}:
        return "greeting"
    if said & {"нет", "нельзя", "откажу"}:
        return "refuse"
    if (text or "").rstrip().endswith("?"):
        return "question"
    if words[:1] not in _AGREED and (said & {"ого", "ух"} or "!" in (text or "")):
        return "surprise"
    return "confirm"


@dataclass
class Mode:
    """Режим одной сессии разговора. Новая сессия (``DialogControl.reset``) режима не наследует.

    ``reset`` эпохи поднимает, ``session_id`` оставляет, поэтому поколение сессии — отдельный
    счётчик: ``session_generation`` +1 на reset. ``replace_epoch`` (стоп) поколение не трогает —
    режим после стопа жив.
    """

    on: bool = False
    session_id: str = ""
    generation: int = 0

    def live(self, session_id: str, generation: int) -> bool:
        return self.on and self.session_id == session_id and self.generation == int(generation)


class SoundAnswerGate:
    """Решение хоста: крик вместо речи, точный текст остаётся речью.

    Каталог читается с диска на каждое решение: он смонтирован томом, набор можно сменить без пересборки.
    """

    def __init__(
        self, manifest_path: str, clip_dir: str, known_names: Sequence[str] = (), name_source: Optional[Any] = None
    ) -> None:
        self.manifest_path = manifest_path
        self.clip_dir = clip_dir
        self.known_names = tuple(known_names)
        # Вызов без аргументов → имена, известные диалогу сейчас. Статический кортеж его не заменяет.
        self.name_source = name_source
        self.mode = Mode()
        # Кто отвечал в прошлый раз: ответ → идентификатор клипа.
        self._last: Dict[str, str] = {}
        # Последний исход, который хост ещё не залогировал. ``None`` — логировать нечего.
        self.last_outcome: Optional[ModeOutcome] = None

    def names(self) -> Tuple[str, ...]:
        """Имена, которые клипом не подменяются: статический список плюс то, что источник отдаёт сейчас."""
        fresh = self.name_source() if self.name_source is not None else ()
        return tuple(dict.fromkeys((*self.known_names, *(str(name) for name in fresh or () if name))))

    def observe(self, text: str, session_id: str, session_generation: int) -> str:
        """Команда человека до хода: ответ на «отвечай словами» звучит уже словами. ``stop`` режим не снимает: рвётся
        только текущий клип.

        Исход включения и снятия остаётся в :attr:`last_outcome` — строку лога строит хост.
        """
        self._drop_if_new_session(session_id, session_generation)
        kind = classify(text)
        if kind == "enable":
            self.mode = Mode(True, session_id, int(session_generation))
            self.last_outcome = ModeOutcome("enabled")
        elif kind == "disable":
            self.mode = Mode(False, session_id, int(session_generation))
            self.last_outcome = ModeOutcome("disabled")
        return kind

    def active(self, session_id: str, session_generation: int) -> bool:
        return self.mode.live(session_id, session_generation)

    def instead_of_speech(self, text: str, session_id: str, session_generation: int) -> Optional[str]:
        """Идентификатор клипа вместо этой реплики, либо ``None`` — реплика звучит речью.

        Точный текст (число, имя, причина ошибки) клипом не подменяется и в пару к клипу не идёт.
        Клипа нет в каталоге или файла нет — тоже речь. Почему клипа нет, остаётся в :attr:`last_outcome` —
        строку лога из него строит хост, не этот модуль.
        """
        if not self.mode.live(session_id, session_generation) or not (text or "").strip():
            return None
        if classify(text):
            return None
        manifest = load_manifest(self.manifest_path)
        choice = choose(
            text,
            manifest,
            self.names(),
            ready=lambda clip: file_ready(self.clip_dir, clip),
            last=tuple(self._last.values()),
        )
        if choice.clip_id is None:
            self.last_outcome = ModeOutcome("no_clip", reason=choice.reason)
            return None
        clip = manifest.by_id(choice.clip_id)
        if clip is None or not file_ready(self.clip_dir, clip):
            self.last_outcome = ModeOutcome("no_clip", clip_id=choice.clip_id, reason="no_file")
            return None
        self.last_outcome = ModeOutcome("clip", clip_id=choice.clip_id, reason=choice.reason)
        self._last[choice.reason] = choice.clip_id
        return choice.clip_id

    def take_outcome(self) -> Optional[ModeOutcome]:
        """Забрать последний исход и забыть его. Хост логирует каждый исход один раз."""
        outcome, self.last_outcome = self.last_outcome, None
        return outcome

    def _drop_if_new_session(self, session_id: str, session_generation: int) -> None:
        """``reset`` поднимает поколение сессии при том же ``session_id`` — режим снимается."""
        if self.mode.session_id and (
            self.mode.session_id != session_id or int(session_generation) != self.mode.generation
        ):
            self.mode = Mode(False, session_id, int(session_generation))


class SpeechAsClip:
    """``ports.say``: в режиме неточный ответ уходит криком, точный — прежней речью, второй реплики нет.

    Хост ставит этот объект вместо метода порта. Параметры названы поимённо: ядро по ним узнаёт, что порт понимает
    ``boundary`` (#4207). За ``*args`` их не видно, и «хватит» рвало счёт посередине числа.
    """

    def __init__(self, gate: SoundAnswerGate, say: Any, publish: Any, session: Any, log: Any) -> None:
        self.gate = gate
        self._say = say
        self._publish = publish
        self._session = session
        self._log = log

    def __call__(
        self,
        turn_id: str,
        epoch: int,
        text: str,
        voice: Optional[str] = None,
        emotion: Optional[str] = None,
        boundary: str = "none",
    ) -> str:
        snap = self._session.snapshot
        # Поколение сессии, не эпоха: стоп эпохи поднимает, режим после него жив (ADR-0175 §1.2).
        clip_id = self.gate.instead_of_speech(text, snap.session_id, _session_generation(snap))
        self.report()
        if clip_id is None:
            if boundary != "none":
                return self._say(turn_id, epoch, text, voice, emotion, boundary=boundary)
            return self._say(turn_id, epoch, text, voice, emotion)
        self._publish(trigger_payload(clip_id))
        return ""

    def report(self) -> None:
        """Строка лога из последнего исхода режима. Исхода нет — строки нет: тишина тоже честная."""
        outcome = self.gate.take_outcome()
        if outcome is not None:
            self._log(log_line(outcome))


def trigger_payload(clip_id: str) -> str:
    """Тело ``/voice/sound/trigger``: тот же JSON, что у ``play_sound``."""
    return json.dumps({"sound": clip_id, "request_id": uuid.uuid4().hex[:8]}, ensure_ascii=False)


def _session_generation(snapshot: Any) -> int:
    """Поколение сессии снимка. Снимок без поля (тест, старый кадр) — одна сессия на всё время."""
    return int(getattr(snapshot, "session_generation", 0))
