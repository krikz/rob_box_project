"""Адаптер Химеры — движка CHIMERA на роботе — на ``BaseTTSProvider`` (ADR-0160 §2.5, #5492).

Химера — физическая модель голоса (лёгкие, связки, тракт), не нейросеть и не облако: закреплённый CLI в образе
(``/opt/chimera``, пин и проверку держит ``rob_box_mcp_tools.chimera_host``). Три тела движка — три голоса каталога
(``tts_voice_registry``: ``chimera_male``, ``chimera_female``, ``chimera_child``).

Русскую речь CLI целиком не читает: ``render speech`` принимает IPA, а русский текст понимает только фронт-энд пения
(``syllables``). Адаптер соединяет их сам:

1. ``chimera syllables "<предложение>"`` — слоги с IPA, ударением и границами слов и фраз;
2. :func:`ipa_of` — слоги в строку IPA: мягкость знаком ``ʲ``, ударение ``ˈ`` перед гласной, запятая — пауза;
3. ``chimera render speech - "<фраза> / <фраза>" <тело>`` — отсчёты 48 кГц в stdout по мере счёта, предложения через
   ``/`` (движок ставит между ними 0,3 с тишины).

Звук не ждёт конца счёта: 27.12.2026 на Sound Pi первые 0,25 с реплики готовы через 0,04 с при любой её длине, а
считает движок впятеро быстрее, чем звучит (``FAST``: 3,9 с звука за 0,62 с). До этого динамик ждал фразу целиком —
0,7 с в середине, 1,2 с у каждой десятой. В динамик идут куски (:meth:`ChimeraTTSProvider.pieces`), целиком реплика
нужна пред-синтезу выступления, шлему и «бурундуку» (:meth:`ChimeraTTSProvider.synthesize_np`): рендер тот же, звук
один и тот же. Частоту, громкость и тишину по краям приводит :mod:`.chimera_sound`.

Флаги сервиса (``capabilities``): цифры НЕ читает (фронт-энд отдаёт их английскому счёту — ``prepare`` пишет числа
словами, ``tts_normalizer``); ударения сам НЕ ставит: слово без знака ударения движок читает по короткой таблице
частых слов, иначе с ударением на первую гласную. Знак — комбинируемый акут после гласной (``молоко́``), ``ё`` ударна
всегда. Ставит его ``prepare`` расстановщиком ``accent`` (нода даёт ``SileroTTSProvider.accent``: он отвечает, пока
модель Silero загружена). Когда голос Химеры выбран, адаптер просит ноду прогреть расстановщик (:meth:`chosen`):
модель Silero грузится в фоне, первые реплики до конца загрузки звучат как прочёл движок. Для них своё имя
адаптер подсказывает сам (:data:`OWN_STRESS`): «Говорю голосом Химера» — первое, что слышит человек.
Знак, пришедший в тексте, не теряется. Текст, каким его получил движок, адаптер пишет в лог («Химера читает»):
по строке видно, стояли ли ударения и какое слово прочитано не так.
Рэп — в такт (#5542): куплет из строк под подложку с тактом ``beat_s`` движок поёт по нотам, ударный слог на доле
(:meth:`ChimeraTTSProvider.verse_np`, :mod:`.chimera_verse`). Одна строка и проза под музыку читаются обычной речью.
"""

from __future__ import annotations

import asyncio
import json
import os
import re
import subprocess
import tempfile
import threading
import wave
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from typing import Any, AsyncIterator, Callable, Iterator, List, Mapping, Optional, Sequence

import numpy as np

from rob_box_llm.tts import TTSAudio, TTSChunk, TTSFormat, TTSSettings
from rob_box_llm.tts_provider_base import BaseTTSProvider, TTSCapabilities, TTSVoice
from rob_box_mcp_tools.chimera_host.invoke import FAST, TIMBRES, ChimeraHost
from rob_box_music.arrange.choir import Clip
from rob_box_music.arrange.rap import rap_flow
from rob_box_music.render.chimera import clip_job

from ..tts_normalizer import spell_out
from ..utils.resample import Thinner, resample_audio
from .beat import LOG_MARK
from .chimera_sound import SAMPLE_RATE, SPEECH_RATE, in_pieces, louder, pcm
from .chimera_verse import TAIL_S, THREADS, on_the_grid, verse_lines, verse_seed

#: Имя голоса каталога — тело движка с этим началом (``chimera_child`` → ``child``).
VOICE_PREFIX = "chimera_"
#: «j» короче этого (с) во фронт-энде движка — знак мягкости согласного (25 мс), а не йот.
SOFT_GLIDE_S = 0.03
#: Согласный длиннее этого (с) — долгий: «нн» между гласными, «щ».
LONG_CONSONANT_S = 0.1
#: Русская «р» фронт-энда — один удар языка, 25 мс: в речи движка он пропадает, «построил карту» слышно как «поставил
#: четыре». Трелью она слышна: распознаватель речи (whisper turbo, 26.12.2026, #5542) разобрал 94 слова из 148 в обычных
#: репликах вместо 69 и 84 из 146 в рэпе вместо 61. В пении трель стоит с 23.12 (``rob_box_music.arrange.verse.clear``).
TAP, TRILL = "ɾ", "r"
#: Пик спетой строки рэпа (:func:`read_wav`): строки куплета поются порознь и должны быть вровень.
TARGET_PEAK = 0.9
#: Имя выхода, по которому движок пишет отсчёты в stdout (заплата ``chimera_speech_stream.patch`` образа голоса), и
#: сколько байт читать за раз: 0,05 с звука, 8 мс счёта.
TO_STDOUT = "-"
READ_BYTES = 4800
#: Сколько ждать один запуск CLI (с): рендер идёт быстрее звука, чанк реплики — секунды.
ENGINE_TIMEOUT_S = 60.0
#: Сколько ждать первый звук реплики (с): обычно 0,05. Дольше - движок завис, реплику читает следующий голос.
FIRST_SOUND_S = 10.0
#: Сколько знаков текста уходит в строку лога «Химера читает».
LOG_TEXT_CHARS = 200

_SENTENCE_END = re.compile(r"[.!?…]+|\n+")
#: Знаки, которые движок читает как границу фразы: остальное между словами — пробел.
_PHRASE_MARKS = ",;:"
_VOWELS = "аеёиоуыэюя"
#: Знак ударения движка: комбинируемый акут ПОСЛЕ гласной.
ACUTE = "\u0301"
_WORD = re.compile(rf"[а-яё+{ACUTE}]+", re.IGNORECASE)
_PLUS_VOWEL = re.compile(rf"\+([{_VOWELS}])", re.IGNORECASE)

#: Запуск CLI до конца (``subprocess.run``) и запуск, чей stdout читают на ходу (``subprocess.Popen``).
Run = Callable[..., Any]
#: Расстановщик ударений: текст → текст, где ударная гласная отмечена ``+`` перед ней («прив+ет», как у Silero).
Accent = Callable[[str], str]
#: Слова, которые адаптер ударяет сам, пока расстановщика нет: основа слова → сколько букв до ударной гласной
#: включительно. Только своё имя: частые слова движок знает сам, а «химера» читает с ударением на «и».
OWN_STRESS = {"химер": 4}


class ChimeraError(RuntimeError):
    """Химера не смогла синтезировать. ``reason`` — короткий код для лога и события, не текст реплики."""

    def __init__(self, reason: str, detail: str = "") -> None:
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


def body_of(voice: str) -> str:
    """Тело движка по голосу каталога (``chimera_child`` → ``child``); голое имя тела тоже годится."""
    body = voice[len(VOICE_PREFIX):] if voice.startswith(VOICE_PREFIX) else voice
    if body not in TIMBRES:
        raise ChimeraError("unsupported_voice", voice)
    return body


def sentences(text: str) -> List[str]:
    """Предложения текста: каждое станет своей фразой движка (своя интонация конца, пауза после).

    Тире и скобки внутри предложения — паузы-запятые: фронт-энд движка границей фразы их не считает.
    """
    out = []
    for piece in _SENTENCE_END.split(text or ""):
        piece = re.sub(r"\s+[—–-]+\s+|[()«»\"]", ", ", piece)
        piece = re.sub(rf"\s*[{_PHRASE_MARKS}](\s*[{_PHRASE_MARKS}])*\s*", ", ", piece).strip(" ,")
        if piece:
            out.append(piece)
    return out


def stressed(text: str, accent: Optional[Accent]) -> str:
    """Текст со знаками ударения движка (акут после гласной) по расстановщику ``accent`` (``+`` перед гласной).

    Текст, где ударения уже стоят, расстановщику не отдаётся: знак в тексте главнее. В слове с одной гласной знак
    не ставится — такое слово движок читает сам (предлоги «на», «под» у него безударны). Расстановщика нет или он
    упал — текст как есть.
    """
    if accent is None or not text or ACUTE in text:
        return text
    try:
        marked = accent(text)
    except Exception:  # noqa: BLE001 — ударения не роняют реплику: звучит без них
        return text

    def word(match: "re.Match[str]") -> str:
        token = match.group(0)
        if sum(token.lower().count(vowel) for vowel in _VOWELS) < 2:
            return token.replace("+", "")
        return _PLUS_VOWEL.sub(lambda hit: hit.group(1) + ACUTE, token).replace("+", "")

    return _WORD.sub(word, marked)


def own_stressed(text: str) -> str:
    """Текст, где своё имя (:data:`OWN_STRESS`) получило знак ударения; текст с ударениями не трогается."""
    if not text or ACUTE in text:
        return text

    def word(match: "re.Match[str]") -> str:
        token = match.group(0)
        lead = next((cut for stem, cut in OWN_STRESS.items() if token.lower().startswith(stem)), 0)
        return token[:lead] + ACUTE + token[lead:] if lead else token

    return _WORD.sub(word, text)


def _consonants(segments: Sequence[Mapping[str, Any]]) -> str:
    """Согласные слога в IPA: короткий «j» после согласного — его мягкость (``ʲ``), долгий согласный — ``ː``, «р» —
    трелью (:data:`TRILL`)."""
    out: List[str] = []
    for segment in segments:
        ipa, duration = str(segment.get("ipa") or ""), segment.get("dur")
        if ipa == "j" and duration is not None and duration < SOFT_GLIDE_S and out:
            out.append("ʲ")
            continue
        ipa = TRILL if ipa == TAP else ipa
        out.append(ipa + ("ː" if duration is not None and duration >= LONG_CONSONANT_S else ""))
    return "".join(out)


def ipa_of(syllables: Sequence[Mapping[str, Any]]) -> str:
    """Слоги фронт-энда движка → строка IPA одной фразы для ``render speech``.

    Ударение — ``ˈ`` перед гласной слога (так его читает разбор IPA движка), граница слова — пробел, граница фразы
    внутри предложения — запятая (пауза 0,16 с). Гласные без редукции, как их отдал фронт-энд: на слух и по
    распознавателю это разборчивее фонетической записи с редукцией (замер в #5492).
    """
    parts: List[str] = []
    last = len(syllables) - 1
    for index, syllable in enumerate(syllables):
        nucleus = syllable.get("nucleus") or {}
        parts.append(_consonants(syllable.get("onset") or ()))
        parts.append(("ˈ" if nucleus.get("stress") == 1 else "") + str(nucleus.get("ipa") or ""))
        parts.append(_consonants(syllable.get("coda") or ()))
        if index == last:
            break
        if syllable.get("phraseEnd"):
            parts.append(", ")
        elif syllable.get("wordEnd"):
            parts.append(" ")
    return "".join(parts)


def read_wav(path: str) -> np.ndarray:
    """WAV движка (16 бит, моно) → float32 в [-1, 1], доведённый до общего уровня (:data:`TARGET_PEAK`)."""
    with wave.open(path, "rb") as handle:
        if handle.getsampwidth() != 2 or handle.getnchannels() != 1 or handle.getframerate() != SAMPLE_RATE:
            raise ChimeraError("bad_audio", f"{handle.getnchannels()} кан., {handle.getsampwidth() * 8} бит, "
                                            f"{handle.getframerate()} Гц")
        samples = np.frombuffer(handle.readframes(handle.getnframes()), dtype="<i2").astype(np.float32) / 32768.0
    peak = float(np.max(np.abs(samples))) if samples.size else 0.0
    if peak <= 0.0:
        raise ChimeraError("empty_audio")
    return samples * np.float32(TARGET_PEAK / peak)


class ChimeraTTSProvider(BaseTTSProvider):
    """Химера: :meth:`refusal`, :meth:`prepare`, синхронные :meth:`pieces` (звук по мере счёта) и :meth:`synthesize_np`
    (реплика целиком), async-контракт."""

    name = "chimera"
    sample_rate = SPEECH_RATE

    def __init__(
        self,
        *,
        logger: Any,
        default_voice: str = "chimera_male",
        host: Optional[ChimeraHost] = None,
        timeout_s: float = ENGINE_TIMEOUT_S,
        run: Run = subprocess.run,
        popen: Run = subprocess.Popen,
        accent: Optional[Accent] = None,
        warm_accent: Optional[Callable[[], None]] = None,
        load_accent: Optional[Callable[[], Any]] = None,
        warm: bool = True,
    ) -> None:
        self._logger = logger
        self._default_voice = default_voice
        self._host = host if host is not None else ChimeraHost()
        self._timeout_s = float(timeout_s)
        self._run = run
        self._popen = popen
        self._accent = accent
        self._warm_accent = warm_accent if warm else None
        self._load_accent = load_accent if warm else None

    # ---- доступность ----

    def refusal(self) -> str:
        """Почему движок звучать не может (нет бинаря, не тот SHA, нет словаря); пусто — может."""
        return self._host.refusal()

    def readiness(self) -> str:
        """Состояние движка одной строкой для лога старта: «готов» или причина отказа."""
        return self.refusal() or "готов"

    def chosen(self) -> None:
        """Голос Химеры выбран (зовёт владелец голоса): прошу прогреть расстановщик ударений.

        Нода грузит модель Silero в фоне (``warm_accent``), повторная просьба ничего не делает. До конца загрузки
        реплики звучат с ударениями движка. Параметр ``chimera_accent_warm: false`` прогрев выключает."""
        if self._warm_accent is not None:
            self._warm_accent()

    # ---- флаги и подготовка текста ----

    def capabilities(self) -> TTSCapabilities:
        """Локальный движок, PCM; цифр не читает, ударений сам не ставит, пауз такта нет: рэп он поёт по нотам."""
        return TTSCapabilities(audio_format_pcm=True, custom_endpoint=True)

    def prepare(self, text: str, beat_s: float = 0.0) -> str:
        """Числа и знаки — словами (русских цифр движок не читает), затем ударения расстановщиком (:func:`stressed`),
        а пока его нет — своё имя (:func:`own_stressed`). Такт рэпа ``beat_s`` в текст не пишется: его берёт
        :meth:`verse_np`, а расстановщика рэп дожидается — ударения и есть его ритм. Знак ударения, пришедший в
        тексте, остаётся как есть."""
        if beat_s > 0:
            self._await_accent()
        return own_stressed(stressed(text if self.capabilities().reads_digits else spell_out(text), self._accent))

    def _await_accent(self) -> None:
        """Дождаться расстановщика ударений: первый рэп голосом Химеры застаёт модель незагруженной (5 с на плате)."""
        if self._load_accent is None:
            return
        try:
            self._load_accent()
        except Exception as exc:  # noqa: BLE001 — без ударений рэп звучит хуже, но звучит
            self._logger.warning(f"⚠️ Химера: расстановщик ударений не загрузился ({exc})")

    def _build_request_payload(
        self, text: str, settings: TTSSettings, voice_meta: Optional[TTSVoice]
    ) -> dict[str, Any]:
        """Аргументы одного рендера: фразы IPA через ``/`` и тело движка."""
        phrases = [ipa for ipa in (self._ipa(sentence) for sentence in sentences(text)) if ipa]
        return {"ipa": " / ".join(phrases), "body": body_of(settings.voice or self._default_voice)}

    # ---- движок ----

    def _command(self, *arguments: str) -> List[str]:
        """Строка запуска CLI; движок звучать не может — :class:`ChimeraError` с причиной отказа."""
        why = self.refusal()
        if why:
            raise ChimeraError(why)
        return [self._host.binary_path(), *arguments]

    def _judge(self, what: str, code: int, stderr: bytes) -> None:
        """Чем кончился запуск: ненулевой код — отказ; сказанное в stderr — в лог."""
        errors = bytes(stderr or b"").decode("utf-8", "replace").strip()
        if code != 0:
            raise ChimeraError("engine_failed", f"{what} код {code}: {errors[:200]}")
        if errors:  # «warning: not said: …» — движок не произнёс символ: в лог, реплика звучит без него
            self._logger.warning(f"🦁 Химера: {errors[:300]}")

    def _engine(self, *arguments: str) -> str:
        """Один запуск CLI → его stdout. Отказ, ненулевой код и таймаут — :class:`ChimeraError` с причиной."""
        command = self._command(*arguments)
        try:
            done = self._run(command, capture_output=True, timeout=self._timeout_s)
        except subprocess.TimeoutExpired as exc:
            raise ChimeraError("timeout", f"{arguments[0]} дольше {self._timeout_s:g} с") from exc
        except OSError as exc:
            raise ChimeraError("launch_failed", str(exc)) from exc
        self._judge(arguments[0], done.returncode, done.stderr)
        return bytes(done.stdout or b"").decode("utf-8", "replace")

    def _listen(self, ipa: str, body: str) -> Iterator[np.ndarray]:
        """Один рендер движка → его отсчёты (48 кГц) кусками, по мере счёта.

        Генератор закрыли — реплику перебили: движок останавливается, а не досчитывает её."""
        command = self._command("render", "speech", TO_STDOUT, ipa, body, FAST)
        try:
            engine = self._popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as exc:
            raise ChimeraError("launch_failed", str(exc)) from exc
        overdue = threading.Event()

        def give_up() -> None:
            overdue.set()
            engine.kill()

        watchdog = threading.Timer(self._timeout_s, give_up)
        watchdog.daemon = True
        watchdog.start()
        with engine:
            try:
                while data := engine.stdout.read(READ_BYTES):
                    yield pcm(data)
                said, code = engine.stderr.read(), engine.wait()
            finally:
                watchdog.cancel()
                engine.kill()
        if overdue.is_set():
            raise ChimeraError("timeout", f"render дольше {self._timeout_s:g} с")
        self._judge("render", code, said)

    def _syllables(self, sentence: str) -> List[Mapping[str, Any]]:
        """Предложение → слоги фронт-энда движка; без слогов (одни знаки) — пусто."""
        try:
            syllables = json.loads(self._engine("syllables", sentence) or "[]")
        except ValueError as exc:
            raise ChimeraError("bad_syllables", str(exc)) from exc
        return syllables if isinstance(syllables, list) else []

    def _ipa(self, sentence: str) -> str:
        """Предложение → фраза IPA; без слогов — пусто."""
        return ipa_of(self._syllables(sentence))

    # ---- синтез ----

    def _announce(self, text: str) -> None:
        """Текст, каким его получил движок, — в лог одной строкой: по ней видно, стояли ли ударения (расстановщик
        прогрет или ещё нет) и какое слово прочитано не так."""
        shown = " ".join(text.split())
        shown = shown if len(shown) <= LOG_TEXT_CHARS else shown[:LOG_TEXT_CHARS] + "…"
        self._logger.info(f"🦁 Химера читает (знаков ударения {text.count(ACUTE)}): «{shown}»")

    def pieces(self, text: str, *, voice: Optional[str] = None) -> Iterator[np.ndarray]:
        """Реплика кусками, пока движок её считает (float32 mono :data:`SPEECH_RATE`): первый — через 0,05 с, дальше
        звук копится впереди динамика. Все предложения — один рендер; частоту, громкость и тишину по краям приводит
        :mod:`.chimera_sound`.

        Текст движку ложится в лог (:meth:`_announce`). Отказ движка — :class:`ChimeraError` на том куске, где он
        случился; текст без единого слога (одни знаки) — ``ChimeraError("nothing_to_say")`` на первом."""
        self._announce(text)
        payload = self._build_request_payload(text, TTSSettings(voice=voice or self._default_voice), None)
        if not payload["ipa"]:
            raise ChimeraError("nothing_to_say")
        thinner = Thinner(SAMPLE_RATE // SPEECH_RATE)
        with closing(self._listen(payload["ipa"], payload["body"])) as heard:
            yield from in_pieces(louder(thinner(samples), payload["body"]) for samples in heard)

    def synthesize_np(self, text: str, *, voice: Optional[str] = None) -> np.ndarray:
        """Та же реплика целиком → float32 mono :data:`SPEECH_RATE`."""
        pieces = list(self.pieces(text, voice=voice))
        if not pieces:
            raise ChimeraError("empty_audio")
        return np.concatenate(pieces)

    def verse_np(self, text: str, bar_s: float, *, voice: Optional[str] = None) -> np.ndarray:
        """Куплет рэпа под такт ``bar_s`` секунд → float32 mono :data:`SPEECH_RATE`, начало записи — начало такта
        (#5542).

        Слоги строк даёт фронт-энд движка, доли — ядро (``arrange.rap``), строки движок поёт по нотам, несколько разом.
        Куплета в тексте нет (одна строка, проза) или движок строку не спел — обычная речь: робот не молчит."""
        lines = [", ".join(sentences(line)) for line in verse_lines(text)]
        try:
            with ThreadPoolExecutor(max_workers=THREADS) as pool:
                flow = rap_flow(list(pool.map(self._syllables, filter(None, lines))), bar_s,
                                body_of(voice or self._default_voice), verse_seed(text), TAIL_S)
                takes = list(pool.map(lambda line: self._sing(line[1], flow.bpm), flow.lines))
        except (ChimeraError, ValueError) as exc:
            self._logger.info(f"{LOG_MARK} chimera: такт {bar_s:.2f} с, без флоу ({exc}) — читаю речью")
            return self.synthesize_np(text, voice=voice)
        self._announce(text)
        self._logger.info(f"{LOG_MARK} chimera: такт {bar_s:.2f} с, строк {len(flow.lines)}, тактов {flow.bars}")
        verse = on_the_grid(flow, takes, SAMPLE_RATE)
        return resample_audio(verse, SAMPLE_RATE, SPEECH_RATE).astype(np.float32)

    def _sing(self, clip: Clip, bpm: float) -> np.ndarray:
        """Строка нотами → float32 mono 48 кГц."""
        job = clip_job(clip, bpm)
        with tempfile.TemporaryDirectory(prefix="chimera-rap-") as folder:
            stem = os.path.join(folder, "line")
            with open(f"{stem}.json", "w", encoding="utf-8") as spec:
                spec.write(job.spec)
            self._engine("render", job.kind, f"{stem}.json", stem, *job.args, FAST)
            return read_wav(f"{stem}.wav")

    @property
    def piece_timeout_s(self) -> float:
        """Сколько ждать первый кусок :meth:`pieces` (с) — :data:`FIRST_SOUND_S`."""
        return FIRST_SOUND_S

    # ---- async-контракт TTSProvider ----

    async def synthesize(self, text: str, *, settings: TTSSettings | None = None) -> TTSAudio:
        """:meth:`prepare` + :meth:`synthesize_np` в пуле потоков → PCM int16."""
        settings = settings or TTSSettings()
        audio_np = await asyncio.to_thread(self.synthesize_np, self.prepare(text), voice=settings.voice)
        pcm = (np.clip(audio_np, -1.0, 1.0) * 32767.0).astype("<i2").tobytes()
        return TTSAudio(samples=pcm, sample_rate=self.sample_rate, format=TTSFormat.PCM)

    async def stream(self, text: str, *, settings: TTSSettings | None = None) -> AsyncIterator[TTSChunk]:
        """Потока нет: один терминальный кусок со всем аудио."""
        audio = await self.synthesize(text, settings=settings)
        yield TTSChunk(samples=audio.samples, sample_rate=audio.sample_rate, finish_reason="stop")


__all__ = [
    "ACUTE",
    "ChimeraError",
    "ChimeraTTSProvider",
    "SAMPLE_RATE",
    "SPEECH_RATE",
    "body_of",
    "OWN_STRESS",
    "ipa_of",
    "own_stressed",
    "read_wav",
    "sentences",
    "stressed",
]
