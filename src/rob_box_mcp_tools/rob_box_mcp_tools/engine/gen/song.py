"""Песня голосом робота (ADR-0158 §2.3, §3.4, PR-7; решение Шифу В8: поём ТЕКУЩИМ голосом).

Конвейер, где решает код, а LLM пишет только слова (ADR-0148)::

    слоты (тема, жанр, настроение) ──► LLM: {title, lyrics} по JSON-схеме (правила — ``data/song.txt``);
      жанр человек не назвал — LLM выбирает его под слова из таблицы ``GEN_STYLES`` (#3665)
      ──► валидатор кода (≤ 950 символов, строки, язык = ``SingPreset.language``; один повтор)
      ──► TTS ТЕКУЩЕГО провайдера/голоса + ``SingPreset`` ──► файл вокала (``rob_box_voice.sing_synth``)
      ──► KIE upload ──► ``add-instrumental`` (теги ``GEN_STYLES[жанр]`` + ``tags_hint``, пол и вес — из пресета)
      ──► кэш (оба варианта, с provider/voice) ──► дека ``PlayerOwner`` (``play_library_track``) ──► фраза кода

Ждать ~75 с вызывающий не может, поэтому :meth:`SongStudio.launch` отдаёт работу фоновому потоку; пока он пишет,
играет мост (решает ``RequestMusicTool``), а итоговую фразу — «песня готова», «не вышло: причина» — строит код из
результата (название и длительность — из кэша, голос — из провайдера; Silero — «запасным голосом»).

Silero не поём вовсе: модель живёт в ``tts_node`` (другой процесс), вторая копия здесь — неизмеренный риск OOM на
Pi. Текущий голос Silero — кандидата ``generate:*`` нет (``blocked``), чойсер берёт кэш/синтез/отказ.

Клон голоса Suno (validation-phrase/create-voice) не используется и не планируется (§2.3, проверка владельца голоса).
"""

from __future__ import annotations

import asyncio
import logging
import shutil
import tempfile
import threading
import time
from dataclasses import dataclass, replace
from importlib.resources import files
from typing import Any, Callable, List, Mapping, Optional, Tuple

from rob_box_music import knowledge as kn

from ...base import MCPToolResult
from ..play_time import record_time
from .budget import Budget
from .pipeline import generate_into_cache
from .provider import GenJob, GenUnavailable

_LOG = logging.getLogger(__name__)

#: Предел текста песни (≈ 80 с вокала, ADR-0158 §2.3) и названия; меньше — песни нет.
SONG_MAX_CHARS = 950
TITLE_MAX = 40
MIN_LINES = 6
MIN_CHARS = 120
#: Клауза сказанных вслух слов — кусок между запятой или концом фразы. Речь после STT всегда одна строка,
#: поэтому :data:`MIN_LINES` для неё недостижим (ход ca5e20f22093, #5222: 138 знаков, 6 клауз, гард #4973 молчал).
#: Шесть — столько же, сколько строк у песни, и на одну больше, чем у короткой темы («зима, снег, звёзды» — три).
SPOKEN_MIN_CLAUSES = 6
#: Доля букв нужного письма в тексте песни (куплет с парой чужих слов — ещё свой язык, смесь языков — нет).
SCRIPT_SHARE = 0.85
#: ``add-instrumental`` отвечает 422 «Please enter negativeTags» без этого поля (прогон 13.10): что Suno не должен петь/добавлять.
NEGATIVE_TAGS = "spoken word, rap, off-key vocals, laughter, crowd noise"
#: Жанр, если его не назвали ни человек, ни автор слов (``GEN_STYLES``): слова человека, спетые дословно.
DEFAULT_GENRE = "rock"
#: Ждать ответ LLM с текстом, секунд (HTTP-таймаут того же размера). Замер на роботе 24.12, 64 песни: старшая
#: модель без рассуждения — 2,8–6,2 с; с рассуждением было 27–39 с, и обещанные полторы минуты не сходились.
LYRICS_DEADLINE_S = 15.0
#: Ждать ``started`` песни на деке, секунд (граница формы ≤ длины песни; мост играет до неё).
STARTED_WAIT_S = 120.0
#: Срок длиннее стольких песен — она точно прозвучит ещё раз. Повторов — срок, делённый на проход деки, с округлением
#: (``audio.repeated``), а проход длиннее песни на паузу до такта: у самой половины обещать повтор рано.
SURE_REPEAT = 1.6
#: Провайдер ``provider_down`` — столько не заказываем снова (ADR-0158 §3.5).
DEAD_FOR_S = 600.0

LYRICS_SCHEMA: Mapping[str, Any] = {
    "type": "object",
    "properties": {"title": {"type": "string", "maxLength": TITLE_MAX},
                   "lyrics": {"type": "string", "maxLength": SONG_MAX_CHARS}},
    "required": ["title", "lyrics"],
    "additionalProperties": False,
}

#: Письмо языка голоса → диапазоны букв (``SingPreset.language``).
_SCRIPTS: Mapping[str, Tuple[Tuple[str, str], ...]] = {
    "ru": (("а", "я"), ("ё", "ё")), "en": (("a", "z"),), "de": (("a", "z"), ("ä", "ü")), "zh": (("一", "鿿"),),
}
LANGUAGE_NAMES = {"ru": "русский", "en": "английский", "de": "немецкий", "zh": "китайский"}

#: Занято: песня уже пишется (одна за раз — стенд и деньги общие).
BUSY_TEXT = "Песню я уже пишу, подожди немного."

#: ``(system, user, schema) -> {"title", "lyrics"}`` — провайдер ``llm_harness`` (DeepSeek, json_object).
LyricsAsk = Callable[[str, str, Mapping[str, Any]], Mapping[str, Any]]


class SongFailed(Exception):
    """Песня не получилась по нашей причине (слова — ``source.REASON_WORDS``); причины провайдера — ``GenUnavailable``."""

    def __init__(self, reason: str, detail: str = "") -> None:
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason
        self.detail = detail


@dataclass(frozen=True)
class SongRequest:
    """Слоты песни: тема словами человека, жанр (ключ ``GEN_STYLES`` или «»), настроение (``MOOD_ENERGY`` или «»)."""

    theme: str
    genre: str = ""
    mood: str = ""
    # слова, которые человек дал сам и просит спеть дословно (#4973); пусто — текст пишет LLM
    lyrics: str = ""
    # слова человека, которых мало для песни («спой с этими словами: зима и снег»): текст пишет LLM, но с ними —
    # слово владельца 19.12 16:40Z: «иногда интересно, чтобы он сочинил, используя слова, если там пара слов всего»
    words: str = ""
    # сколько звучать, секунд («спой песню на пять минут», #3609): песня повторяется; не назвал — один раз
    seconds: Optional[float] = None


@dataclass(frozen=True)
class Song:
    title: str
    lyrics: str
    # жанр, который автор слов подобрал под них; ключ таблицы ли это, решает ``song_tags``
    genre: str = ""


@dataclass(frozen=True)
class SongResult:
    """Что получилось — из ответов провайдеров, а не из головы: по этому строится фраза успеха."""

    track_id: str
    title: str
    duration_s: float
    provider: str
    voice: str
    task_id: str
    credits: float


def rules_text() -> str:
    return files("rob_box_mcp_tools.data").joinpath("song.txt").read_text(encoding="utf-8")


def _script_share(text: str, language: str) -> float:
    ranges = _SCRIPTS.get(language, _SCRIPTS["ru"])
    letters = [c for c in text.lower() if c.isalpha()]
    ours = [c for c in letters if any(lo <= c <= hi for lo, hi in ranges)]
    return len(ours) / len(letters) if letters else 0.0


def check_song(title: str, lyrics: str, language: str) -> str:
    """Что не так с текстом, или «» (ADR-0158 §3.4). Проверяем то, что код проверить может; «свой, не перевод»
    проверить нечем (§9) — это правило скилла."""
    lines = [ln for ln in lyrics.splitlines() if ln.strip()]
    # Два отказа — два сообщения (#5092): одно на оба врало диагностике. Строки важнее.
    problems = ((not title.strip() or len(title) > TITLE_MAX, f"название от 1 до {TITLE_MAX} символов"),
                (len(lyrics) > SONG_MAX_CHARS, f"текст длиннее {SONG_MAX_CHARS} символов"),
                (len(lines) < MIN_LINES, f"строк мало: нужно от {MIN_LINES}, есть {len(lines)}"),
                (len(lyrics) < MIN_CHARS, f"символов мало: нужно от {MIN_CHARS}, есть {len(lyrics)}"),
                (_script_share(lyrics, language) < SCRIPT_SHARE, f"текст должен быть на языке «{language}»"))
    return next((why for bad, why in problems if bad), "")


def lyrics_schema(request: SongRequest) -> Mapping[str, Any]:
    """Схема ответа автора. Жанр человек не назвал — автор выбирает его из таблицы под свои слова: детская песенка
    про воробушка выходила роком с дисторшном (#3665)."""
    if request.genre in kn.GEN_STYLES:
        return LYRICS_SCHEMA
    genre = {"type": "string", "enum": list(kn.GEN_STYLES)}
    return {**LYRICS_SCHEMA, "properties": {**LYRICS_SCHEMA["properties"], "genre": genre},
            "required": [*LYRICS_SCHEMA["required"], "genre"]}


def _genre_line(genre: str) -> str:
    """Жанр в просьбе автору: названный человеком или вся таблица, чтобы выбрать."""
    if genre in kn.GEN_STYLES:
        return kn.GEN_STYLES[genre].name
    choice = ", ".join(f"{key} ({style.name})" for key, style in kn.GEN_STYLES.items())
    return f"выбери сам под тему и настроение, ключ — в поле genre: {choice}"


def lyrics_prompt(request: SongRequest, language: str, problem: str = "") -> str:
    genre = _genre_line(request.genre)
    lines = [f"Просьба человека: {request.theme}", f"Жанр: {genre}", f"Настроение: {request.mood or 'на твой выбор'}",
             f"Язык: {LANGUAGE_NAMES.get(language, language)}"]
    if request.words:
        lines.append(f"Слова человека — они должны прозвучать в песне: {request.words}")
    if problem:
        lines.append(f"Прошлый ответ не принят: {problem}. Исправь.")
    return "\n".join(lines)


def write_lyrics(ask: LyricsAsk, request: SongRequest, language: str, rules: str) -> Song:
    """Текст песни от LLM + проверка кода. Невалидное — один повтор с названной причиной; второй отказ или ошибка
    LLM — ``SongFailed("lyrics")`` (ADR-0148: без синтетических ретраев сверх одного)."""
    system, problem = rules.replace("{language}", LANGUAGE_NAMES.get(language, language)), ""
    schema = lyrics_schema(request)
    for _attempt in (1, 2):
        try:
            answer = ask(system, lyrics_prompt(request, language, problem), schema)
        except Exception as exc:  # noqa: BLE001 — LLM не роняет заказ
            raise SongFailed("lyrics", f"LLM: {type(exc).__name__}: {exc}") from exc
        title, lyrics = str(answer.get("title") or "").strip(), str(answer.get("lyrics") or "").strip()
        problem = check_song(title, lyrics, language)
        if not problem:
            return Song(title, lyrics, str(answer.get("genre") or ""))
        # Отклонённый текст LLM — в лог (#5092): в следующий раз причина видна, не гадается.
        _LOG.warning(f"🎤 [song] отклонённый текст: {lyrics!r}")
    raise SongFailed("lyrics", problem)


def harness_lyrics_ask(env: Optional[Mapping[str, str]] = None, log: Callable[[], Any] = lambda: _LOG
                       ) -> Optional[LyricsAsk]:
    """``LyricsAsk`` над провайдером ``llm_harness`` (тот же, что у разбора фраз и выбора); нет ключа — ``None``.

    Слова пишет старшая модель без рассуждения: рифмы и смысл у неё лучше, чем у быстрой, а :func:`check_song`
    с первого раза прошли 63 песни замера из 64."""
    from ..chooser_model import build_provider, run_sync, writer_model

    provider = build_provider("llm_harness", env, timeout_s=LYRICS_DEADLINE_S)
    if provider is None:
        log().warning("🎤 [song] LLM для текстов выключена: нет ключа/конфига llm_harness — петь не умею")
        return None

    model = writer_model(env)

    def ask(system: str, user: str, schema: Mapping[str, Any]) -> Mapping[str, Any]:
        answer = provider.complete_json(system, user, schema, think=False, model=model)
        return run_sync(asyncio.wait_for(answer, LYRICS_DEADLINE_S))

    return ask


def song_tags(request: SongRequest, tags_hint: str, by_words: str = "") -> Tuple[str, str]:
    """``(ключ жанра, EN-теги Suno)``: жанр человека, иначе подобранный под слова ``by_words``; сами теги — из
    таблицы ``GEN_STYLES`` + подсказка пресета, не от LLM."""
    genre = next((key for key in (request.genre, by_words) if key in kn.GEN_STYLES), DEFAULT_GENRE)
    return genre, ", ".join(t for t in (kn.GEN_STYLES[genre].tags, tags_hint) if t)


def voice_label(provider: str, voice: str) -> str:
    """Имя голоса для фразы: ``display_name`` каталога, иначе id."""
    from rob_box_dialog_host.tts_voice_registry import voice_info_for

    info = voice_info_for(provider, voice)
    return str(info["display_name"]) if info else voice


def sung_by(provider: str, voice: str) -> str:
    """«голосом X» или «запасным голосом X» (Silero — запасной, офлайн-последний в цепочке TTS; ADR-0158 §2.3)."""
    return f"{'запасным ' if provider == 'silero' else ''}голосом {voice_label(provider, voice)}"


def wait_text(provider: str, voice: str, bridge: bool) -> str:
    """Фраза на время ожидания (В4): факты — от кода. «Минуты полторы» — слова за :data:`LYRICS_DEADLINE_S` и
    ``add-instrumental`` за ~75 с (замер 13.10)."""
    tail = " Пока играет своё." if bridge else ""
    return f"Пишу песню, пою {sung_by(provider, voice)} — минуты полторы.{tail}"


def done_text(result: SongResult, seconds: Optional[float] = None) -> str:
    """Фраза готовности — до первой ноты песни. Длина — самой песни; срок человека ``seconds`` длиннее
    (:data:`SURE_REPEAT`) — сказано и то, что песня повторится."""
    from rob_box_dialog_host.media_phrases import duration_text

    again = 0 < SURE_REPEAT * result.duration_s < (seconds or 0)
    more = f" — повторю её, чтобы хватило на {duration_text(seconds, accusative=True)}" if again else ""
    return (f"Песня «{result.title}» готова, {duration_text(result.duration_s)}{more}. "
            f"Пою {sung_by(result.provider, result.voice)}.")


def failed_words(reason: str) -> str:
    """Причина провала словами — одна таблица ``source.REASON_WORDS`` (и причины провайдера, и наши)."""
    from rob_box_music.source import REASON_WORDS

    return REASON_WORDS.get(reason, reason)


def current_voice(provider: Optional[str], actual_voice: Optional[str] = None) -> Tuple[str, str]:
    """``(провайдер, голос)`` сейчас: оба — из ``/voice/tts/provider_state`` (``node.actual_tts_provider`` /
    ``actual_tts_voice``: то, что реально звучит; выбор хранит ``tts_node``), нет голоса — дефолт провайдера.
    Нет провайдера — ``no_voice``."""
    if not provider:
        raise SongFailed("no_voice", "провайдер TTS ещё не известен")
    if actual_voice:
        return provider, actual_voice
    from rob_box_dialog_host.tts_voice_registry import default_voice_for

    return provider, default_voice_for(provider)


#: Язык песен робота, когда голос не привязан к языку (MiniMax: язык задаёт ``language_boost`` при любом голосе —
#: прогон 13.10: дефолтный ``male-qn-qingse`` числится китайским, и песня вышла на китайском).
ROBOT_LANGUAGE = "ru"
UNBOUND_LANGUAGE_PROVIDERS = ("minimax",)


def song_language(provider: str, preset_language: str) -> str:
    """Язык текста песни: у голосов, привязанных к языку (Yandex, Silero), — язык пресета; у MiniMax — язык робота."""
    return ROBOT_LANGUAGE if provider in UNBOUND_LANGUAGE_PROVIDERS else preset_language


def text_language(text: str) -> str:
    """Язык по письменности текста: ключ ``_SCRIPTS`` с наибольшей долей букв, либо «».

    Русский текст остаётся русским (защита прогона 13.10), китайский — китайским (#4973).
    Смешанный текст — по доминирующей письменности, и доля ниже ``SCRIPT_SHARE`` языком
    не считается, как в :func:`check_song`."""
    shares = {lang: _script_share(text, lang) for lang in _SCRIPTS}
    best = max(shares, key=lambda lang: shares[lang])
    return best if shares[best] >= SCRIPT_SHARE else ""


def order_language(provider: str, preset_language: str, lyrics: str) -> str:
    """Язык заказа: из поданных слов, если их письменность однозначна, иначе — :func:`song_language`.

    Пустые слова или смесь письменностей язык не задают, и действует прежняя защита
    языка робота."""
    return text_language(lyrics) or song_language(provider, preset_language)


def voice_sings(provider: str, voice_language: str, language: str) -> bool:
    """Сможет ли голос спеть текст этого языка. MiniMax язык задаёт ``language_boost`` при любом
    голосе (``UNBOUND_LANGUAGE_PROVIDERS``); голос, привязанный к языку, поёт только свой.
    Голос не подменяется."""
    if provider in UNBOUND_LANGUAGE_PROVIDERS:
        return True
    return voice_language.lower().startswith(language.lower())


def is_given_lyrics(text: str) -> bool:
    """Текст сам дотягивает до песни: от ``MIN_LINES`` строк и от ``MIN_CHARS`` символов.

    Короче — тема, не слова (#5092). Пороги те же, что у :func:`check_song`, не ниже.
    Сказанную вслух речь этот порог не ловит: у неё нет переводов строк — её судит
    :func:`is_spoken_lyrics` (#5222)."""
    lines = [ln for ln in text.splitlines() if ln.strip()]
    return len(lines) >= MIN_LINES and len(text) >= MIN_CHARS


def _clauses(text: str) -> int:
    """Сколько клауз в одной строке: куски между запятой, точкой, вопросом и восклицанием.

    Точка с запятой и многоточие — та же граница. Перевод строки клаузой не считается:
    многострочный текст судит :func:`is_given_lyrics`."""
    count, piece = 0, ""
    for char in text:
        if char in ",.;?!…":
            if piece.strip():
                count += 1
            piece = ""
        else:
            piece += char
    return count + 1 if piece.strip() else count


def is_spoken_lyrics(text: str) -> bool:
    """Однострочная речь сама дотягивает до поданных слов, а не до темы (#5222).

    Порог — от ``MIN_CHARS`` знаков и от ``SPOKEN_MIN_CLAUSES`` клауз. Длина та же, что у
    песни: короче 120 знаков шести клауз не набрать осмысленным текстом. Клауз столько же,
    сколько строк у песни, и на одну больше короткой темы («зима, снег, звёзды» — три клаузы,
    «джаз для вечера» — одна). Порог подобран на ходе ca5e20f22093: тема 138 знаков и 6 клауз
    ушла в KIE, потому что :func:`is_given_lyrics` требует строки. Многострочный текст здесь
    не судится — у него свой порог."""
    if "\n" in text or len(text) < MIN_CHARS:
        return False
    return _clauses(text) >= SPOKEN_MIN_CLAUSES


def spoken_lines(text: str) -> str:
    """Сказанные вслух слова одной строкой (:func:`is_spoken_lyrics`) — строки песни по границам клауз.

    Граница та же, что у :func:`_clauses`: запятая, точка, точка с запятой, вопрос, восклицание, многоточие; знак
    остаётся в конце своей строки. Слова и их порядок не меняются — меняются только переводы строк (#4973). Текст,
    который не дотягивает до сказанных слов, и многострочный текст возвращаются как есть."""
    if not is_spoken_lyrics(text):
        return text
    lines: List[str] = []
    piece = ""
    for char in text:
        piece += char
        if char in ",.;?!…":
            if piece.strip(" ,.;?!…"):
                lines.append(piece.strip())
                piece = ""
    if piece.strip():
        lines.append(piece.strip())
    return "\n".join(lines)


#: Знаки конца клаузы для названия песни (:func:`song_title`).
_TITLE_CLAUSE_END = ",.;:!?…—"


def song_title(theme: str) -> str:
    """Название песни из темы: не длиннее ``TITLE_MAX`` и без обрыва слова (#4973, живьём 19.12: тема — сами слова
    песни, и робот сказал «Песня «Зима пришла в наш тихий город, снег ложи» готова»). Длинная тема — её первая клауза,
    если влезает («Зима пришла в наш тихий город»), иначе целые слова до предела; знак на конце снимается."""
    text = " ".join((theme or "").split())
    if len(text) <= TITLE_MAX:
        return text
    cut = next((i for i, char in enumerate(text) if char in _TITLE_CLAUSE_END), len(text))
    first = text[:cut].strip()
    if first and len(first) <= TITLE_MAX:
        return first
    head = text[: TITLE_MAX + 1]
    words = head.rsplit(" ", 1)[0] if " " in head else head[:TITLE_MAX]  # одно длинное слово — режем по пределу
    return words.rstrip(" " + _TITLE_CLAUSE_END + "-") or text[:TITLE_MAX]


def given_song(request: SongRequest) -> Song:
    """Песня из дословных слов человека: LLM её не пишет, :func:`check_song` не обходится (#4973).

    Название — тема в пределах ``TITLE_MAX`` без обрыва слова (:func:`song_title`); пустая тема — «Песня». Слова,
    сказанные вслух одной строкой («спой песню с этими словами: …» голосом), бьются на строки по клаузам
    (:func:`spoken_lines`): у речи после STT переводов строк нет, и :func:`check_song` отвечал «строк мало»
    вместо песни. Не проходит проверку — ``SongFailed("lyrics")`` с названной причиной, как и текст от LLM."""
    title = song_title(request.theme) or "Песня"
    lyrics = spoken_lines(request.lyrics.strip())
    language = text_language(lyrics) or ROBOT_LANGUAGE
    problem = check_song(title, lyrics, language)
    if problem:
        raise SongFailed("lyrics", problem)
    return Song(title, lyrics)


def verbatim_refusal(provider: str, voice: str, voice_language: str, lyrics: str) -> str:
    """Почему дословные слова петь нельзя, или «»: язык текста и голос не сходятся.

    Решение до заказа (ADR-0148): отказ здесь не тратит кредитов и не подменяет голос.
    Пустая строка — петь можно. Смесь письменностей языком не считается, и действует
    :func:`song_language`."""
    language = text_language(lyrics)
    if not language or voice_sings(provider, voice_language, language):
        return ""
    name = LANGUAGE_NAMES.get(language, language)
    return f"Эти слова — {name}, а {sung_by(provider, voice)} их не поёт."


class _Language:
    """Прокси бэкенда пения: подаёт TTS язык песни вместо языка из каталога голоса (``song_language``)."""

    def __init__(self, inner: Any, language: str) -> None:
        self._inner, self._language = inner, language
        self.provider, self.fmt = inner.provider, inner.fmt

    def synth(self, text: str, preset: Any) -> Any:
        return self._inner.synth(text, replace(preset, language=self._language))


def _sing(provider: str, voice: str, lyrics: str, path: str, language: str = "") -> Any:
    """Вокал текущим голосом в файл; бэкенды пения создаются на заказ (Silero не остаётся в памяти).

    ``language`` — язык заказа (:func:`order_language`): у MiniMax он уходит в ``language_boost``.
    Пусто — язык робота (защита прогона 13.10)."""
    from rob_box_voice.sing_synth import SingSynthError, default_backends, synth_vocal_to_file

    sung = language or song_language(provider, "")
    backends = {name: _Language(b, sung) if name in UNBOUND_LANGUAGE_PROVIDERS else b
                for name, b in default_backends().items()}
    try:
        return synth_vocal_to_file(provider, voice, lyrics, path, backends=backends)
    except SingSynthError as exc:
        raise SongFailed(vocal_reason(exc.reason), f"{provider}:{voice}: {exc}") from exc


def vocal_reason(synth_reason: str) -> str:
    """Причина провала по коду ``SingSynthError``: ``vocal_<код>``, если у кода есть слова, иначе общее ``vocal``."""
    from rob_box_music.source import REASON_WORDS

    reason = f"vocal_{synth_reason}"
    return reason if reason in REASON_WORDS else "vocal"


class SongStudio:
    """Песня заказом: ``make`` — блокирующий конвейер, ``launch`` — то же в фоне с озвучкой итога.

    ``library`` — ленивый доступ к ``GeneratedMusicLibrary``; ``voice`` — ``() -> (провайдер, голос)``; ``play`` —
    ``(track_id, seconds=срок, если назван) -> MCPToolResult`` (``play_library_track``); ``speak`` — реплика роботом
    (тот же ``speak_text``); ``stop`` — снять мост перед песней; ``sing`` — вокал в файл (подменяется в тестах)."""

    def __init__(self, provider: Any, library: Callable[[], Any], lyrics: LyricsAsk, voice: Callable[[], Tuple[str, str]],
                 play: Callable[..., Any], speak: Callable[[str], None], *,
                 started: Callable[[str], Any] = lambda track_id: None,
                 sing: Callable[..., Any] = _sing, rules: Callable[[], str] = rules_text,
                 clock: Callable[[], float] = time.monotonic, log: Callable[[], Any] = lambda: _LOG) -> None:
        self._provider, self._library, self._lyrics, self._voice = provider, library, lyrics, voice
        self._play, self._speak, self._sing, self._rules = play, speak, sing, rules
        self._started = started  # ждать ``started`` дольше: трек деки встаёт на ближайшую границу формы (до её длины)
        self._clock, self._log = clock, log
        self._lock = threading.Lock()
        self._busy = False
        self._turn: Optional[str] = None  # ход, заказавший идущую песню (LLM зовёт request_music и generate_music подряд)
        self._dead_until = 0.0

    # ── что видит чойсер пути ──
    def has_key(self) -> bool:
        return bool(self._provider.configured)

    def blocked(self) -> str:
        """Причина, по которой песню заказывать нельзя (жёсткий фильтр кода), или «». Silero (запасной голос) не поём:
        его модель живёт в ``tts_node``, а вторая копия в этом процессе — неизмеренный риск OOM на Pi."""
        try:
            return "silero_voice" if self._voice()[0] == "silero" else ""
        except SongFailed:
            return ""

    def provider_ok(self) -> bool:
        return self._clock() >= self._dead_until

    def voice(self) -> Tuple[str, str]:
        """``(провайдер, голос)`` сейчас; ``SongFailed("no_voice")``, если провайдер ещё не известен."""
        return self._voice()

    def voice_id(self) -> str:
        """Голос сейчас (для фильтра кэша «спето этим голосом»); не знаем — «»."""
        try:
            return self._voice()[1]
        except SongFailed:
            return ""

    def busy(self) -> bool:
        return self._busy

    def ordered_in(self, turn: Optional[str]) -> bool:
        """Идущую песню заказал этот же ход: второй вызов тула того же хода — не новый заказ."""
        return bool(self._busy and turn and turn == self._turn)

    # ── конвейер ──
    def make(self, request: SongRequest) -> SongResult:
        library = self._library()
        if library is None:
            raise SongFailed("no_track", "кэш генераций недоступен")
        provider, voice = self._voice()
        if provider == "silero":  # страховка: чойсер сюда не пускает (blocked)
            raise SongFailed("silero_voice", "Silero в этом процессе не грузим")
        from rob_box_dialog_host.tts_voice_registry import SingPresetUnknown, sing_preset_for

        try:
            preset = sing_preset_for(provider, voice)
        except SingPresetUnknown as exc:
            raise SongFailed("no_preset", str(exc)) from exc
        started = self._clock()
        # дословные слова поёт как есть; отказ «голос не поёт» — до заказа,
        # в ``song_order.voice_refusal``
        song = given_song(request) if request.lyrics.strip() else None
        language = order_language(provider, preset.language, song.lyrics if song else "")
        if song is None:
            song = write_lyrics(self._lyrics, request, language, self._rules())
        workdir = tempfile.mkdtemp(prefix="rbx-song-")
        try:
            vocal = self._sing(provider, voice, song.lyrics, f"{workdir}/vocal", language=language)
            genre, tags = song_tags(request, preset.tags_hint, song.genre)
            job = GenJob(kind="robot_song", style_key=genre, title=song.title, style_tags=tags,
                         negative_tags=NEGATIVE_TAGS, lyrics=song.lyrics, audio_path=vocal.path,
                         audio_weight=preset.audio_weight, vocal_gender=preset.vocal_gender,
                         theme=request.theme)
            made = generate_into_cache(self._provider, library, Budget(library), job, tts_provider=provider,
                                       voice=voice, early=True, log=self._log)
        finally:
            shutil.rmtree(workdir, ignore_errors=True)
        saved = next((s for s in made.saved if s.get("success")), None)
        if saved is None:
            raise SongFailed("no_track", f"задача {made.task_id} без сохранённых треков")
        self._log().info(f"🎤 [song] «{song.title}» {provider}:{voice} жанр={genre} task={made.task_id} "
                         f"credits={made.credits:g} track={saved['id']} за {self._clock() - started:.0f} с")
        library.generated.note(str(saved["id"]))  # «эта песня» (#4216): сочинённая сейчас, а не старая с тем же названием
        return SongResult(str(saved["id"]), song.title, float(saved.get("duration_ms") or 0) / 1000.0, provider, voice,
                          made.task_id, made.credits)

    # ── фон ──
    def launch(self, request: SongRequest, on_failed: Callable[[str], str], turn: Optional[str] = None,
               play: Optional[Callable[..., Any]] = None) -> bool:
        """Запустить ``make`` в фоне; ``False`` — уже пишется другая песня. Итог говорит голос: ``done_text`` или
        ``on_failed(причина)``; песня играет с деки сразу после готовности — ``play`` (мост ожидания
        ``BridgeHold``: входит кроссфейдом, ADR-0158 PR-8), иначе ``play_library_track``."""
        with self._lock:
            if self._busy:
                return False
            self._busy, self._turn = True, turn
        threading.Thread(target=self._run, args=(request, on_failed, play or self._play), name="rbx-song",
                         daemon=True).start()
        return True

    def _run(self, request: SongRequest, on_failed: Callable[[str], str], play: Callable[..., Any]) -> None:
        try:
            result = self.make(request)
            played = play(result.track_id, **record_time(request.seconds))
            if self._late_start(played):
                self._log().info(f"🎤 [song] «{result.title}» ждёт границы формы на деке — мост играет до неё")
                played = MCPToolResult(success=True)
            if getattr(played, "success", False):
                self._say(done_text(result, request.seconds))
            else:
                self._log().warning(f"🎤 [song] не заиграла: {getattr(played, 'error', '')}")
                self._say(on_failed("play_failed"))
        except (SongFailed, GenUnavailable) as exc:
            reason = exc.reason
            if reason == "provider_down":
                self._dead_until = self._clock() + DEAD_FOR_S
            self._log().warning(f"🎤 [song] не вышло: {exc}")
            if reason == "lyrics" and request.lyrics.strip():
                # Отклонённый текст песни — в лог (#5092): в следующий раз причина видна, не гадается.
                self._log().warning(f"🎤 [song] отклонённый текст: {request.lyrics!r}")
            self._say(on_failed(reason))
        except Exception as exc:  # noqa: BLE001 — поток не должен молчать
            self._log().error(f"🎤 [song] сбой: {type(exc).__name__}: {exc}")
            self._say(on_failed("internal"))
        finally:
            self._busy = False

    def _late_start(self, played: Any) -> bool:
        """``play_library_track`` ждёт ``started`` 6 с, а трек деки встаёт на границу формы (до ~длины песни):
        ``not_started`` — не отказ; ждём событие этого запуска дольше, пока играет мост."""
        data = getattr(played, "data", None) or {}
        if getattr(played, "success", False) or data.get("reason") != "not_started" or not data.get("track_id"):
            return False
        event = self._started(str(data["track_id"]))
        return bool(event is not None and getattr(event, "event", "") == "started")

    def _say(self, text: str) -> None:
        try:
            self._speak(text)
        except Exception as exc:  # noqa: BLE001 — реплика не должна ронять поток
            self._log().warning(f"🎤 [song] реплика не сказана: {type(exc).__name__}: {exc}")


__all__ = ["BUSY_TEXT", "DEFAULT_GENRE", "STARTED_WAIT_S", "LYRICS_SCHEMA", "LyricsAsk", "Song", "SongFailed", "SongRequest",
           "SongResult", "SongStudio", "check_song", "is_given_lyrics", "is_spoken_lyrics", "order_language",
           "song_language",
           "text_language",
           "current_voice", "done_text", "failed_words", "given_song", "harness_lyrics_ask", "lyrics_prompt",
           "lyrics_schema", "rules_text", "song_tags", "sung_by", "verbatim_refusal", "voice_sings", "wait_text",
           "write_lyrics"]
