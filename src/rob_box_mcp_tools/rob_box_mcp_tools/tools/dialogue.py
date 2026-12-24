#!/usr/bin/env python3
"""
dialogue.py - Инструменты для управления диалогом с пользователем

Инструменты:
- SpeakTextTool: Произнести текст голосом (TTS)
- ListenForResponseTool: Ждать ответ пользователя (STT)
"""

from __future__ import annotations
from typing import List

from rob_box_core.speaker_names import INVALID_SPEAKER_NAMES

from rob_box_core import speech_client

from ..base import MCPTool, MCPToolParameter, MCPToolResult
from ..owner_event import OwnerEvents, owner_events
from rob_box_dialog.knowledge import VOICE_DEFAULT_ARG
from rob_box_dialog.words import name_key, profile_name

from ..mcp_auth import OPERATOR_SENDER
from ..topic_publish import current_sender
from ..voice_request import VoiceOutcome, outcome_data, resolve_speak_voice, voice_requests
from ..animations import (
    KNOWN_ANIMATIONS,
    normalize_animation,
)


# Issue #1219 — LLM voice selection: единый реестр голосов живёт в
# rob_box_voice (чистый Python, без ROS). Ленивый импорт с fallback,
# чтобы пакет оставался импортируемым без rob_box_voice (CI linter).
try:
    from rob_box_dialog_host.tts_voice_registry import (
        default_voice_for,
        providers_overview,
        resolve_voice,
        robot_default_voice,
        voices_for,
        voices_info_for,
    )
except ImportError:  # pragma: no cover — fallback для minimal environments
    def default_voice_for(provider: str) -> str:
        return ""

    def robot_default_voice() -> tuple:
        return "", ""

    def resolve_voice(provider: str, requested) -> tuple:
        return (requested or ""), False

    def voices_for(provider: str) -> list:
        return []

    def voices_info_for(provider: str) -> list:
        return []

    def providers_overview(active: str = "") -> list:
        return []

# Issue #1709 — Unicode-script guard: LLM иногда вставляет в speak_text
# иероглифы/деванагари, TTS их бормочет. Общий pure-Python модуль в
# rob_box_voice (как tts_voice_registry). Ленивый импорт с no-op
# fallback — пакет должен оставаться импортируемым без rob_box_voice.
try:
    from rob_box_voice.tts_text_guard import (
        analyze as analyze_foreign_scripts,
        describe as describe_foreign_scripts,
        should_skip as should_skip_foreign_scripts,
    )
except ImportError:  # pragma: no cover — fallback для minimal environments
    def analyze_foreign_scripts(text: str, provider=None):
        return None

    def describe_foreign_scripts(report) -> str:
        return "guard unavailable"

    def should_skip_foreign_scripts(text: str, threshold: float = 0.10, provider=None) -> bool:
        return False


def _active_tts_provider(node) -> str:
    """Активный TTS-провайдер для валидации голосов (issue #1229).

    Приоритет: фактический провайдер от tts_node (``node.actual_tts_provider``,
    после фолбека minimax→yandex это yandex) → параметр ``tts_provider``
    (номинальный, из YAML) → дефолт ``minimax``.

    Без этого speak_text/set_voice валидировали голоса по номинальному
    провайдеру, LLM выбирала minimax-голоса (male-chengshu и т.п.),
    которых нет у yandex после фолбека, и робот говорил тем же голосом.
    """
    actual = getattr(node, "actual_tts_provider", None)
    if actual:
        return str(actual)
    try:
        return str(node.get_parameter("tts_provider").value or "minimax")
    except Exception:  # noqa: BLE001 — stub/tests без параметра
        return "minimax"


class SpeakTextTool(MCPTool):
    """Инструмент для произнесения текста голосом."""

    def __init__(self, node):
        super().__init__(node)
        # Динамический импорт во время выполнения
        from rob_box_dialog_msgs.msg import SpeechEvent

        # ADR-0150 PR-3 (#3688): речь — одним клиентом (SpeechRequest), итог
        # чанка — событием владельца речи (SpeechEvent), а не JSON-эхом.
        speech_client.prepare(node, "request", "cancel")
        # Анимацию лица тул больше не публикует: эмоцию аргумента ``animation`` видит диалог (стадия executing
        # хода) и красит ею рефлексы speaking/done через ExpressionRequest (ADR-0150 PR-3b, #3690).
        self.speech_event_sub = node.create_subscription(
            SpeechEvent, "/voice/speech/event", self._on_speech_event, 10
        )
        # speech_id -> {text, voice}: текст чанка для лога исхода (issue #1709).
        self.pending_speeches: dict = {}
        import threading
        self.pending_speeches_lock = threading.Lock()

    def _on_speech_event(self, ev) -> None:
        """Итог нашего чанка от владельца речи: лог с ПОЛНЫМ текстом (issue #1709).

        Чужие реплики (общий топик) и промежуточные события пропускаются. Что такое «конец реплики» и его
        статус (``done``/``cancelled``/``rejected``) - ``speech_client.is_speech_end`` / ``KIND_STATUS`` (PR-15 15-0c).
        """
        if not speech_client.is_speech_end(ev):
            return
        status = speech_client.KIND_STATUS[int(ev.kind)]
        with self.pending_speeches_lock:
            known = self.pending_speeches.pop(ev.speech_id, None)
        if known is None:
            return
        self._log_chunk_outcome(
            speech_id=ev.speech_id,
            text=known["text"],
            voice=known["voice"],
            success=status == "done",
            error=None if status == "done" else f"{status}:{ev.reason}",
            known=True,
        )

    def unfinished(self, speech_ids) -> List[str]:
        """Чанки (``data["speech_ids"]`` исхода), которые ещё не договорены: играют или ждут очереди."""
        with self.pending_speeches_lock:
            return [speech_id for speech_id in speech_ids if speech_id in self.pending_speeches]

    def hush(self, speech_ids) -> None:
        """Оборвать недоговорённые чанки сейчас: говорить их больше незачем (сет диджея сняли на речи начала)."""
        for speech_id in self.unfinished(speech_ids):
            speech_client.cancel(self.node, agent="personality", speech_id=speech_id, reason="set_stopped",
                                 boundary="now")

    def _log_chunk_outcome(
        self,
        *,
        speech_id: str | None,
        text: str,
        voice: str,
        success: bool,
        error=None,
        known: bool,
    ) -> None:
        """Залогировать исход чанка с ПОЛНЫМ текстом (issue #1709).

        Acceptance issue #1709: «Логи TTS должны включать ``voice: <name>``
        + ``text: <full_text>`` для КАЖДОГО чанка (включая
        failed/interrupted)». До фикса ``_on_tts_finished`` печатал только
        ``speech_id`` + ``success``, поэтому по логу нельзя было понять,
        что именно бормотал робот в прерванном чанке — а именно там и
        сидели иероглифы (юзер слышал «хинди», в логе пусто).

        * успех → INFO;
        * провал/прерывание известного чанка → **WARNING** (это то, что
          диагностика ищет grep'ом);
        * чужой ``speech_id`` (общий топик, issue #776) → DEBUG, чтобы не
          засорять лог.

        Текст НЕ обрезается: смысл фикса — видеть его целиком.
        """
        sid = f"{speech_id[:8]}..." if speech_id else "None"
        detail = (
            f"speech_id={sid} success={success} "
            f"voice={voice or 'default'} "
            f"error={error!r} "
            f"text={text!r}"
        )
        if not known:
            # Чужой/повторный finished — штатное поведение общего топика.
            self.log_debug(f"🔔 TTS finished (не наш чанк): {detail}")
        elif success:
            self.log_info(f"🔔 TTS finished: {detail}")
        else:
            self.log_warning(f"❌ TTS чанк НЕ произнесён: {detail}")

    @property
    def name(self) -> str:
        return "speak_text"

    @property
    def description(self) -> str:
        return (
            "Произнести текст голосом через TTS. "
            "ИСПОЛЬЗУЙ ЭТО вместо возврата JSON с SSML. "
            "ОБЯЗАТЕЛЬНО указывай animation - это покажет соответствующую анимацию на LED матрице робота (happy, sad, police_lights, и т.д.). "
            "Можешь вызвать несколько раз для разных фраз, делать паузы между ними через play_sound или play_animation."
        )

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: голосовая реплика от ЛИЧНОСТИ
        # робота (TTS). Срез ``personality`` — dialog_node и
        # avatar_supervisor оба имеют его; оператор (ТАРС) зовёт
        # ``say`` (slice=operator.speech) вместо ``speak_text``.
        return "personality"

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="text",
                type="string",
                description="Текст для произнесения. Можно использовать русские ударения (+ после гласной).",
                required=True,
            ),
            MCPToolParameter(
                name="voice",
                type="string",
                description=(
                    "Голос TTS для этой реплики (опционально, issue #1219). "
                    "Имя голоса активного провайдера, напр. alena/zahar (Yandex), "
                    "Russian_ReliableMan/Russian_BrightHeroine (MiniMax), aidar/baya (Silero). "
                    "Если голос не указан — используется голос, установленный set_voice, "
                    "иначе дефолтный голос провайдера. Неизвестный/недоступный голос "
                    "заменяется на дефолтный, фактический голос придёт в voice_used результата."
                ),
                required=False,
            ),
            MCPToolParameter(
                name="animation",
                type="string",
                description=(
                    "Анимация для отображения на LED матрице во время речи. "
                    "Выбирай подходящую анимацию для контекста (эмоциональные: happy, sad, angry, surprised; "
                    "специальные: police_lights, fire_truck, thinking, и т.д.). "
                    "Псевдонимы нормализуются: neutral→idle, excited→happy, confused→thinking, talk→talking. "
                    "Если указано неизвестное значение — будет warning в лог и анимация останется без изменений."
                ),
                required=False,
                enum=list(KNOWN_ANIMATIONS),
                # Нестрогий enum: список ведёт LLM к реальным именам, но
                # ``execute`` умеет нормализовать псевдонимы и русские
                # названия — валидация не должна рубить их до нормализации.
                enum_strict=False,
            ),
        ]

    # Максимальная длина чанка для Yandex TTS (лимит ~250 символов SSML)
    _MAX_CHUNK_CHARS = 200

    @staticmethod
    def _split_sentences(text: str, max_len: int = 200) -> list:
        """Разбивает текст на предложения не длиннее max_len символов.

        Сначала режет по знакам конца предложения (. ! ? ;), потом при
        необходимости разбивает слишком длинные куски по запятым/пробелам.
        """
        import re
        # Разбиваем по концу предложений, сохраняя разделители
        raw = re.split(r'(?<=[.!?;])\s+', text.strip())
        chunks: list = []
        buf = ""
        for part in raw:
            part = part.strip()
            if not part:
                continue
            candidate = (buf + " " + part).strip() if buf else part
            if len(candidate) <= max_len:
                buf = candidate
            else:
                if buf:
                    chunks.append(buf)
                # Если одно предложение само по себе длиннее лимита — бьём по запятым
                if len(part) > max_len:
                    sub_parts = re.split(r'(?<=,)\s+', part)
                    sub_buf = ""
                    for sp in sub_parts:
                        sub_candidate = (sub_buf + " " + sp).strip() if sub_buf else sp
                        if len(sub_candidate) <= max_len:
                            sub_buf = sub_candidate
                        else:
                            if sub_buf:
                                chunks.append(sub_buf)
                            # Последний резорт — режем по словам
                            words = sp.split()
                            word_buf = ""
                            for w in words:
                                wc = (word_buf + " " + w).strip() if word_buf else w
                                if len(wc) <= max_len:
                                    word_buf = wc
                                else:
                                    if word_buf:
                                        chunks.append(word_buf)
                                    word_buf = w
                            sub_buf = word_buf
                    buf = sub_buf
                else:
                    buf = part
        if buf:
            chunks.append(buf)
        return [c for c in chunks if c.strip()]

    def execute(self, text: str, animation: str = "neutral", voice: str | None = None) -> MCPToolResult:
        """Произнести текст."""
        import re
        import uuid

        # Issue #1219 — LLM voice selection: определяем активного провайдера
        # (фактический от tts_node после фолбека, иначе ROS-параметр
        # tts_provider; дефолт minimax — совпадает с tts_node.yaml).
        provider = _active_tts_provider(self.node)
        # Резолв голоса (issue #1219, Q6/Q7): разовый voice= из speak_text
        # важнее установленного set_voice; если оба отсутствуют — дефолт
        # провайдера. Неизвестный голос → дефолт + voice_used в результате.
        # Без voice= - пусто: реплика звучит текущим голосом tts_node (его выбор хранит владелец голоса, PR-4 ч.3).
        voice_used, voice_fell_back = resolve_speak_voice(provider, voice)
        if voice and voice_fell_back:
            self.log_warning(
                f"⚠️ Голос '{voice}' недоступен у провайдера '{provider}' — "
                f"использую дефолтный '{voice_used}'"
            )

        # 🔴 FIX (live 06.08): LLM (MiniMax-M3) иногда ВКЛЮЧАЕТ параметры
        # вызова В ТЕКСТ: text='...128 ударов!", animation="happy"'.
        # Вырезаем вшитый синтаксис `, animation="..."` / `, voice="..."` в
        # конце строки (опционально с лишней закрывающей кавычкой перед
        # запятой, одинарными кавычками, пробелами вокруг `=` и хвостовым
        # `)`), иначе TTS читает «анимейшин хеппи».
        text = re.sub(
            r'"?\s*,\s*(?:animation|voice|rate|pitch)\s*=\s*["\'][^"\']*["\']\s*\)?\s*$',
            '',
            text,
        )
        text = re.sub(r'\)\s*$', '', text) if text.endswith(')') else text
        text = text.strip()

        # Issue #1709 — ПОЛНЫЙ текст в логе (а не первые 50 символов): без
        # него нельзя восстановить, что именно ушло в TTS, когда чанк
        # падает или его прерывают.
        self.log_info(
            f"Произношение текста: animation={animation} "
            f"voice={voice_used} text={text!r}"
        )

        if not text:
            return MCPToolResult(success=False, error="Пустой текст", message="Текст не может быть пустым")

        # Issue #1709 — Unicode-script guard. LLM периодически вставляет в
        # speak_text иероглифы/деванагари/арабицу; TTS такой текст бормочет
        # (юзер слышал «что-то на хинди»). Если текст в основном состоит из
        # букв неподдерживаемых письменностей (>10%, см. tts_text_guard) —
        # НЕ произносим: логируем warning с полным текстом и возвращаем
        # честную ошибку, чтобы LLM переписала фразу транслитом.
        # #3728: решает возможность активного провайдера (MiniMax читает CJK, Yandex/Silero нет).
        _guard_report = analyze_foreign_scripts(text, provider)
        if _guard_report is not None and should_skip_foreign_scripts(text, provider=provider):
            self.log_warning(
                "🚫 [issue 1709] Чанк не произнесён: слишком много символов "
                f"неподдерживаемых письменностей — "
                f"{describe_foreign_scripts(_guard_report)}, "
                f"voice={voice_used}, text={text!r}"
            )
            return MCPToolResult(
                success=False,
                error="unsupported_script",
                data={
                    "text": text,
                    "foreign_ratio": round(_guard_report.ratio, 4),
                    "scripts": list(_guard_report.scripts),
                    "voice_used": voice_used,
                    "provider": provider,
                },
                message=(
                    "Текст не произнесён: содержит символы неподдерживаемых "
                    f"письменностей ({', '.join(_guard_report.scripts)}). "
                    "Перепиши фразу русскими буквами (транслитерацией) — "
                    "например «идиома звучит как „вай го“»."
                ),
            )

        # Нормализация анимаций: псевдонимы и русские названия приводятся к
        # реальному имени манифеста, всё остальное падает в "talking"
        # (робот же говорит) — текст при этом произносится в любом случае.
        requested_animation = animation
        animation = normalize_animation(animation, fallback="talking")
        if requested_animation and animation != str(requested_animation).strip().lower():
            if animation == "talking":
                self.log_warning(
                    f"⚠️ Неизвестная анимация '{requested_animation}' — "
                    f"использую 'talking', текст будет произнесён"
                )

        # Разбиваем текст на чанки ≤ _MAX_CHUNK_CHARS (лимит Yandex TTS)
        chunks = self._split_sentences(text, self._MAX_CHUNK_CHARS)
        if len(chunks) > 1:
            self.log_info(f"✂️ Текст разбит на {len(chunks)} чанков (длина: {len(text)} символов)")

        from rob_box_core.utterance import Utterance

        chunks_total = len(chunks)
        speech_ids = []
        for i, chunk in enumerate(chunks):
            speech_id = str(uuid.uuid4())
            speech_ids.append(speech_id)
            # Issue #1709 — ПОЛНЫЙ текст и голос чанка для лога его исхода.
            with self.pending_speeches_lock:
                self.pending_speeches[speech_id] = {"text": chunk, "voice": voice_used}
            # Issue #1219 — фактический голос после валидации; tts_node резолвит
            # его ещё раз по РЕАЛЬНОМУ провайдеру и шлёт voice_changed.
            speech_client.say(
                self.node,
                Utterance(text=chunk, voice=voice_used, speech_id=speech_id),
                agent="personality",
            )
            self.log_info(
                f"📤 TTS чанк {i+1}/{len(chunks)}: speech_id={speech_id[:8]} "
                f"voice={voice_used} text={chunk!r}"
            )

        self.log_info(f"✅ TTS запрос(ов) принято: {chunks_total} (асинхронный режим)")
        return MCPToolResult(
            success=True,
            data={
                "text": text,
                "animation": animation,
                "chunks": chunks_total,
                "speech_ids": speech_ids,
                "async": True,
                # Issue #1219 — LLM voice selection (Q6): фактический голос
                # после валидации + провайдер, для которого он выбран.
                "voice_used": voice_used,
                "provider": provider,
                "voice_fell_back": voice_fell_back,
            },
            message=(
                f"TTS запрос отправлен ({chunks_total} чанк(ов)): {text[:50]}... "
                f"[voice: {voice_used}, provider: {provider}]"
            ),
        )


class ListenForResponseTool(MCPTool):
    """Инструмент для ожидания ответа пользователя."""

    # Issue #3107: the tool used to publish ``listen:<timeout>`` on
    # ``/voice/stt/request``, which no node has ever subscribed to (stt_node
    # listens continuously). The real effect lives in the caller:
    # dialog_node leaves the agent loop when it sees a
    # ``listen_for_response`` tool result and keeps the dialogue open.

    @property
    def name(self) -> str:
        return "listen_for_response"

    @property
    def description(self) -> str:
        return (
            "Ждать ответ пользователя через речь. "
            "Робот активирует микрофон и будет ждать ответа (таймаут 30 секунд). "
            "ИСПОЛЬЗУЙ когда задал вопрос пользователю или ждёшь продолжения диалога."
        )

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: STT-gate. Срез ``personality``.
        return "personality"

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="timeout_seconds",
                type="integer",
                description="Таймаут ожидания в секундах (по умолчанию 30)",
                required=False,
            ),
            MCPToolParameter(
                name="prompt_text",
                type="string",
                description="Текст-подсказка что ждёшь от пользователя (для логирования)",
                required=False,
            ),
        ]

    def execute(self, timeout_seconds: int = 30, prompt_text: str = "") -> MCPToolResult:
        """Активировать режим ожидания ответа."""
        self.log_info(f"Ожидание ответа пользователя (таймаут: {timeout_seconds}s)")

        if prompt_text:
            self.log_info(f"Подсказка: {prompt_text}")

        return MCPToolResult(
            success=True,
            data={"timeout_seconds": timeout_seconds, "prompt_text": prompt_text},
            message=f"Жду ответ пользователя ({timeout_seconds}s таймаут)",
        )


class EstimateTtsDurationTool(MCPTool):
    """Estimate TTS playback duration for a given text (#949).

    Uses a calibrated chars-per-second constant for Russian TTS with
    the ROBBOX chipmunk 2x speedup effect.  Accurate enough for the
    LLM to plan music arrangements timed to rap/poem duration.
    """

    #: Calibrated Russian TTS speed with chipmunk 2x (chars/second).
    #: Derived from v20 log: 947 chars / 27.8 s chipmunk playback ≈ 34 cps.
    #: Using a conservative 30 cps to leave headroom for SSML overhead.
    DEFAULT_CHARS_PER_SECOND: float = 30.0

    def __init__(self, node) -> None:
        super().__init__(node)

    @property
    def name(self) -> str:
        return "estimate_tts_duration"

    @property
    def description(self) -> str:
        return (
            "Оценить длительность TTS-озвучки для заданного текста в секундах. "
            "Используется для планирования аранжировки музыки под длительность рэпа/стиха. "
            "Возвращает estimate_sec (float) — примерное время звучания с учётом chipmunk-ускорения."
        )

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: TTS-budget evaluation. personality.
        return "personality"

    @property
    def parameters(self) -> list:
        return [
            MCPToolParameter(
                name="text",
                type="string",
                description="Текст для оценки длительности озвучки.",
                required=True,
            ),
            MCPToolParameter(
                name="chars_per_second",
                type="number",
                description=(
                    "Скорость озвучки (символов/сек). По умолчанию 30 — "
                    "калиброванное значение для русского TTS с chipmunk 2x."
                ),
                required=False,
            ),
        ]

    @property
    def execution_type(self):
        from ..base import ToolExecutionType
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, text: str, chars_per_second: float | None = None) -> MCPToolResult:
        cps = float(chars_per_second) if chars_per_second is not None else self.DEFAULT_CHARS_PER_SECOND
        cps = max(1.0, cps)  # safety floor
        estimate_sec: float = round(len(text) / cps, 1)
        self.log_info(
            f"[estimate_tts_duration] text_len={len(text)}, cps={cps}, "
            f"estimate={estimate_sec}s"
        )
        return MCPToolResult(
            success=True,
            data={
                "estimate_sec": estimate_sec,
                "text_length": len(text),
                "chars_per_second": cps,
            },
            message=(
                f"Оценка длительности: ~{estimate_sec}с "
                f"({len(text)} символов при {cps} симв/с)"
            ),
        )


#: Топик исходов ``speaker_id_node`` (биометрия фразы и ack регистрации), ``SpeakerResult``.
SPEAKER_RESULT_TOPIC = "/voice/speaker/result"


class RegisterSpeakerTool(MCPTool):
    """Issue #1077 + #1101 — регистрация голоса спикера через LLM tool.

    LLM вызывает этот tool когда:
    - Пользователь сказал «меня зовут X» (LLM извлёк имя из контекста)
    - LLM хочет спросить имя незнакомца (name=null → publish ask_event)

    Tool публикует в /voice/speaker/register JSON {"name": "...", "utterance_id": "..."}
    speaker_id_node получает d-vector этой фразы и сохраняет embedding.

    #3793 (ADR-0148, ADR-0150 §5.2): исход — не публикация, а ``SpeakerResult``
    владельца (registered / register_error{too_short|…}) с тем же
    ``utterance_id``; нет события к дедлайну класса ``action.identity`` —
    ``timeout``. Фразу исхода строит код (``phrases``), модель её не придумывает.
    """

    #: SpeakerResult registered|register_error от speaker_id_node по utterance_id
    event_source = SPEAKER_RESULT_TOPIC

    def __init__(self, node):
        super().__init__(node)
        from std_msgs.msg import String
        self._speaker_register_pub = node.create_publisher(
            String, "/voice/speaker/register", 10
        )
        # Issue #1101 — rename коррекции («я не X, я Y») публикуются на
        # ОТДЕЛЬНЫЙ топик /voice/speaker/rename: speaker_id_node слушает
        # rename на нём (_on_rename_request), а /voice/speaker/register
        # принимает только {"name": ...} и игнорирует {old_name,new_name}.
        self._speaker_rename_pub = node.create_publisher(
            String, "/voice/speaker/rename", 10
        )
        # #3793: подписка сразу — исход регистрации по представлению
        # (её шлёт dialog_node до вызова LLM) приходит раньше вызова тула.
        register_events(node)

    @property
    def name(self) -> str:
        return "register_speaker"

    @property
    def description(self) -> str:
        return (
            "Зарегистрировать голос текущего собеседника в voice biometric DB "
            "(resemblyzer d-vector). Вызывай когда: (1) пользователь "
            "представился фразой типа «меня зовут X» / «моё имя X» — извлеки "
            "имя из user_input и передай name=ИМЯ (Cyrillic, ≥2 буквы, с "
            "заглавной); (2) хочешь узнать имя незнакомца — передай name=null "
            "и спроси «Как вас зовут?» через speak_text. "
            "ВАЖНО: НЕ передавай служебные слова «зовут», «имя», «меня», "
            "«зовут-это», «зовут меня» — это шумовые токены из фразы, а не "
            "реальные имена. Извлеки имя из контекста вручную (например, для "
            "фразы «робот меня зовут Денис говорю» — передай name=\"Денис\"). "
            "Ответ тула — исход: голос записан, не записан (с причиной) или "
            "ответа не дождались."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description=(
                    "Имя спикера для регистрации (Cyrillic). "
                    "Передай null/None если хочешь спросить имя незнакомца — "
                    "робот спросит «Как вас зовут?» и ждёт ответа. "
                    "Если пользователь ИСПРАВЛЯЕТ имя («я не X, я Y») — "
                    "передай name=Y и old_name=X."
                ),
                required=False,
            ),
            MCPToolParameter(
                name="old_name",
                type="string",
                description=(
                    "Предыдущее имя (если пользователь исправляет: "
                    "«я не Эйджик, я Денчик» → old_name='Эйджик', name='Денчик'). "
                    "Опусти, если пользователь представляется впервые."
                ),
                required=False,
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: speaker-id registration (d-vector).
        # personality.
        return "personality"

    @property
    def destructive(self) -> bool:
        return False

    # Issue #1101 — noise-name guard. LLM sometimes passes the trigger
    # word instead of the actual name ("робот меня зовут" → name="зовут"
    # instead of name="Денис"). Without this filter every such call
    # produced a junk row in /data/speakers.db (``name='Зовут'``). The
    # set covers the highest-frequency false positives observed on the
    # robot on 2026-08-10/11 (see PR-1101 cleanup migration notes).
    #
    # Issue #2932 — расширено заглушечными/служебными именами.
    # LLM иногда вызывает register_speaker(name="unknown") вместо того,
    # чтобы спросить настоящее имя (или подставляет технический
    # плейсхолдер вроде "Guest"/"User"/"Speaker"). Без фильтра тул
    # публиковал регистрацию под именем "Unknown" в /voice/speaker/register.
    # Сравнение — точное совпадение ЦЕЛОГО (уже lower()-нутого) имени,
    # НЕ substring/prefix — поэтому настоящие имена вроде "Юзеф" или
    # "Гостомысл" фильтр не задевают.
    # architecture audit 2026-09-29, ADR-0145: единый набор в rob_box_core.
    # "null"/"none" перехватываются веткой выше (issue #1101) — в наборе они
    # безвредны (dead-match), но синхронизируют все три копии.
    _NOISE_NAMES: frozenset[str] = INVALID_SPEAKER_NAMES

    def execute(
        self,
        name: str | None = None,
        old_name: str | None = None,
        utterance_id: str | None = None,
        self_intro_name: str | None = None,
        intro_registered: bool | None = None,
        known_speaker_name: str | None = None,
    ) -> MCPToolResult:
        """Зарегистрировать голос.

        ``utterance_id`` — СКРЫТЫЙ аргумент (issue #2842): его нет в
        :attr:`parameters` (LLM его не видит), его подставляет
        ``LLMToolCallAdapter`` из контекста хода dialog_node
        (``llm_adapter.TURN_CONTEXT_ARGS``), вырезая то, что прислала LLM.

        Issue #2925 — ещё три скрытых аргумента того же хода:
        ``self_intro_name`` (как человек назвал себя в реплике, если
        назвал), ``intro_registered`` (робот уже сам отправил регистрацию
        по этому представлению) и ``known_speaker_name`` (кем реплика
        УВЕРЕННО узнана по голосу). По ним — :func:`register_speaker_gate`.

        #5238 (ADR-0148): если модель не передала ``name``, а в реплике
        человек назвал себя (``self_intro_name`` — детерминированное решение
        кода ``speaker_adapter.named_self`` → ``words.self_intro_name``, то
        же значение, с которым :func:`register_speaker_gate` сверяет имя
        модели), имя регистрации — это имя из реплики. Подстановка в самом
        начале, до :func:`voice_already_named` и :meth:`_rename_refusal`:
        :func:`rename_gate` при пустом ``name`` молчит, и защита «чужой
        профиль не переименовывается» была бы обойдена, подставь имя после
        неё. Если и в реплике имени нет — отказ ``name_required`` (#5235).
        """
        import json
        from std_msgs.msg import String

        # #5238 (ADR-0148): решение кода, не догадка LLM. self_intro_name — то же
        # значение, с которым register_speaker_gate сверяет имя модели. До любых
        # гейтов: rename_gate при пустом name молчит и пропустил бы чужой профиль.
        if _missing_speaker_name(name):
            said = (self_intro_name or "").strip()
            if said:
                self.log_info(f"[register_speaker] name не передан — имя из реплики: {said!r}")
                name = said

        # Step 1 — if old_name provided, rename the existing entry first. Issue #4095: переименование по old_name
        # проходит гейт (:func:`rename_gate`) ДО публикации - профиль не получает имя, которым человек себя не называл,
        # и чужой профиль не переименовывается чужим голосом.
        if voice_already_named(name, known_speaker_name):
            # М10 n723: голос уверенно узнан под ЭТИМ именем - переименовывать нечего (old_name - прежнее имя того же
            # профиля или чужое); дальше обычная регистрация, как без old_name: исход «уже знаю», а не отказ.
            old_name = None
        refused = self._rename_refusal(old_name, name, self_intro_name, known_speaker_name)
        if refused is not None:
            return refused
        # #5235: имени нет ни в аргументах, ни в реплике — не успех и не переименование.
        # Раньше публикация rename с new_name=old_name возвращала success=True, и диалог
        # говорил «Запомнил тебя, None.». Имя из реплики уже подставлено выше (#5238).
        if _missing_speaker_name(name):
            self._log_name_required(name)
            return _name_required_result(old_name)
        self._publish_rename(old_name, name)
        # Имя в профиль - в именительном падеже (``words.profile_name``): модель пишет «Тамарой» как услышала (#4118).
        name_clean = profile_name(name)
        # Issue #1101 (live 11.08) — LLM sometimes serialises a real
        # ``null`` JSON value through OpenAI tool-call as the literal
        # string ``"null"`` (or ``"None"``). Without this branch the
        # speaker_id_node persists an embedding under ``name='Null'``
        # — a fresh junk row in /data/speakers.db. Treat ``"null"``
        # the same as ``None``: ask the user.
        if name_clean.lower() in {"null", "none"}:
            # #5235: литерал "null"/"None" — то же, что пустое имя. Раньше success=True
            # (ask_required) без status, и v2 записывал событие done.
            self._log_name_required(name_clean)
            return _name_required_result(old_name)
        if len(name_clean) < 2:
            return MCPToolResult(
                success=False,
                data={"error": "name_too_short"},
                message=f"Имя '{name}' слишком короткое — минимум 2 символа",
            )
        # Issue #1101 — reject trigger-word leakage from the user phrase.
        # Without this guard the LLM passes the first token after
        # «зовут» rather than the actual name (e.g. "робот меня зовут
        # Денис говорю" → name="Зовут"), polluting /data/speakers.db.
        if name_clean.lower() in self._NOISE_NAMES:
            self.log_info(
                f"[register_speaker] rejected noise name {name_clean!r} "
                "— LLM must extract actual name from user_input"
            )
            return MCPToolResult(
                success=False,
                data={"error": "noise_name", "received": name_clean},
                message=(
                    f"Имя '{name_clean}' выглядит как служебное слово из "
                    "фразы («зовут», «имя», «меня»). Извлеки реальное имя "
                    "из контекста (например, для «робот меня зовут Денис "
                    'говорю» — передай name="Денис") и вызови тул ещё раз.'
                ),
            )
        # Issue #2829 (ADR-0131 PR-2) — utterance_id ТЕКУЩЕГО хода:
        # speaker_id_node регистрирует ИМЕННО фразу, в которой человек
        # представился, а не "следующую фразу кого угодно" (см.
        # speaker_id_node._on_register_request).
        # Issue #2842 — при tool_provider=ros_mcp тул исполняется в
        # процессе mcp_server, ``self.node`` — НЕ dialog_node, и
        # атрибута хода у него нет. Поэтому источник правды — скрытый
        # аргумент ``utterance_id`` из подписанного запроса /mcp/execute
        # (его подставляет dialog_node через LLMToolCallAdapter).
        # getattr — только фолбек для in-process исполнения на самом
        # dialog_node.
        if utterance_id is None:
            utterance_id = getattr(self.node, "_current_turn_utterance_id", None)
        # Issue #2925 — регистрация согласуется с тем, что человек сказал
        # о себе в ЭТОЙ реплике (см. register_speaker_gate).
        gated = self._gate_result(
            name_clean, self_intro_name, intro_registered, known_speaker_name,
            utterance_id,
        )
        if gated is not None:
            return gated
        if not utterance_id:
            # speaker_id_node без фразы откажет всегда (no_utterance_context, #2829) — исход известен без запроса.
            return self._outcome(name_clean, "rejected", "no_utterance_context", sent_by_robot=False)

        def publish(request_id: str) -> None:
            msg = String()
            msg.data = json.dumps({"name": name_clean, "utterance_id": request_id}, ensure_ascii=False)
            self._speaker_register_pub.publish(msg)
            self.log_info(f"[register_speaker] published name={name_clean!r} utterance_id={request_id}")

        # #3793: исход — SpeakerResult владельца с тем же utterance_id, а не публикация.
        _, event = register_events(self.node).ask(publish, register_deadline_s(), request_id=utterance_id)
        return self._outcome(name_clean, *register_outcome(event), sent_by_robot=False)

    def _outcome(self, name: str, status: str, reason: str | None, sent_by_robot: bool) -> MCPToolResult:
        """Результат тула по исходу регистрации (#3793): фраза — код (``phrases``), при отказе она же в ``error``
        (модель при неуспехе видит error)."""
        phrase = register_phrase(status, reason, name)
        self.log_info(f"[register_speaker] '{name}': {status} {reason or ''} (sent_by_robot={sent_by_robot})".rstrip())
        data = {"name": name, "status": status, "reason": reason, "sent_by_robot": sent_by_robot}
        return MCPToolResult(success=status == "done", data=data, message=phrase,
                             error=None if status == "done" else phrase)

    def _log_name_required(self, name: str | None) -> None:
        """#5235: имя не передано или это литерал null/None — отказ валидации, не вопрос «спроси»."""
        self.log_info(f"[register_speaker] name={name!r} → name_required (не успех, не публикую)")

    def _publish_rename(self, old_name: str | None, name: str | None) -> None:
        """Issue #1101 — поправка имени («я не X, я Y»): rename идёт на
        /voice/speaker/rename (speaker_id_node._on_rename_request), НЕ на
        register: register-хендлер читает только {"name": ...} и
        игнорировал бы {old_name, new_name} как пустое имя. Вынесено из
        :meth:`execute` (issue #2925, бюджет CC ADR-0021)."""
        import json
        from std_msgs.msg import String

        old_clean = _rename_source(old_name)
        if old_clean is None:
            return
        rename_msg = String()
        # Новое имя - в именительном падеже, как и при регистрации (``words.profile_name``, #4118).
        new_name = profile_name(name)
        rename_msg.data = json.dumps(
            {"old_name": old_clean, "new_name": new_name or old_clean},
            ensure_ascii=False,
        )
        self._speaker_rename_pub.publish(rename_msg)
        self.log_info(
            f"[register_speaker] rename {old_clean!r} → "
            f"{new_name!r}"
        )

    def _rename_refusal(
        self,
        old_name: str | None,
        name: str | None,
        self_intro_name: str | None,
        known_speaker_name: str | None,
    ) -> MCPToolResult | None:
        """Issue #4095 — отказ переименования по ``old_name`` (:func:`rename_gate`) или ``None`` (переименовываем).

        Ответ — исход для диалога v2 (``status=rejected`` + ``reason`` = ключ фразы кода ``identity.rejected.<reason>``),
        запрос на ``/voice/speaker/rename`` не уходит: живая /data общая с людьми, профиль нельзя портить."""
        old_clean = _rename_source(old_name)
        verdict = None if old_clean is None else rename_gate(old_clean, name, self_intro_name, known_speaker_name)
        if verdict is None:
            return None
        shown = (name or "").strip()
        self.log_warning(
            f"[register_speaker] #4095 ОТКАЗ переименования {old_clean!r} → {shown!r} ({verdict}): "
            f"голос уверенно узнан как {known_speaker_name!r}, в реплике человек назвал себя {self_intro_name!r}"
        )
        if verdict == "not_own_profile":
            message = (
                f"Профиль '{old_clean}' НЕ переименован: по голосу это {known_speaker_name}, а не {old_clean}. "
                "Чужой профиль голосом другого человека не переименовывается. Не говори, что запомнил новое имя."
            )
        else:
            message = (
                f"Профиль '{old_clean}' НЕ переименован в '{shown}': в этой реплике человек так себя не называл. "
                "Не говори, что запомнил новое имя; если в реплике был факт о человеке — сохрани его через memory_save."
            )
        return MCPToolResult(
            success=False,
            data={"error": verdict, "status": "rejected", "reason": verdict, "received": shown,
                  "old_name": old_clean, "known_speaker": known_speaker_name},
            message=message,
        )

    def _gate_result(
        self,
        name: str,
        self_intro_name: str | None,
        intro_registered: bool | None,
        known_speaker_name: str | None,
        utterance_id: str | None = None,
    ) -> MCPToolResult | None:
        """Issue #2925 — ответ тула без публикации, или ``None`` (публикуем).

        #3793: регистрацию по представлению уже отправил робот — второй
        запрос не уходит, но ответ — её исход (``SpeakerResult`` с тем же
        ``utterance_id``, пришедший до вызова тула или в пределах дедлайна),
        а не «уже отправлена» (живой прогон 21.10: too_short, а LLM сказала
        «Записал вас»).
        """
        verdict = register_speaker_gate(
            name, self_intro_name, intro_registered, known_speaker_name
        )
        if verdict is None:
            return None
        if verdict == "intro_already_sent":
            self.log_info(
                f"[register_speaker] #2925: регистрация по представлению "
                f"'{self_intro_name}' уже отправлена роботом в этом ходе — "
                f"повторный запрос name={name!r} не публикую, жду её исход"
            )
            if not utterance_id:
                return self._outcome(self_intro_name, "timeout", None, sent_by_robot=True)
            _, event = register_events(self.node).ask(None, register_deadline_s(), request_id=utterance_id)
            return self._outcome(self_intro_name, *register_outcome(event), sent_by_robot=True)
        self.log_warning(
            f"[register_speaker] #2925 ОТКАЗ: name={name!r} — в реплике "
            f"человек не представлялся, а голос уверенно узнан как "
            f"'{known_speaker_name}'. Новый профиль не завожу."
        )
        return MCPToolResult(
            success=False,
            data={"error": "not_self_introduction",
                  # исход для диалога v2 (``command_turn.owner_event``): статус и причина - ключ фразы кода
                  # ``identity.rejected.not_self_introduction``, а не обрывок текста ``message`` (#4054)
                  "status": "rejected", "reason": "not_self_introduction",
                  "received": name, "known_speaker": known_speaker_name},
            message=(
                f"Имя '{name}' НЕ зарегистрировано: в этой реплике человек "
                f"не называл себя, а по голосу это {known_speaker_name}. "
                "Не говори, что запомнил нового человека; если в реплике "
                "был факт о человеке — сохрани его через memory_save."
            ),
        )


def _missing_speaker_name(name: str | None) -> bool:
    """#5235: имени для регистрации нет — ``None``, пусто или одни пробелы.

    Литерал ``"null"``/``"None"`` сюда не входит: его ещё надо прогнать через
    ``profile_name`` (регистр, пробелы по краям). ``self_intro_name`` сюда не
    подставляется: это делает :meth:`RegisterSpeakerTool.execute` в самом
    начале (#5238), до гейтов, и только когда ``name`` пуст.
    """
    return name is None or name.strip() == ""


_NAME_REQUIRED_TEXT = (
    "имени нет ни в аргументах, ни в реплике: укажи name и вызови register_speaker ещё раз."
)


def _name_required_result(old_name: str | None) -> MCPToolResult:
    """#5235: отказ валидации, не успех.

    ``status=rejected`` обязателен: без него старое ядро (``owner_event``: статуса нет и
    ``is_error`` ложь → ``done``) запишет успех, а каталог скажет «Запомнил тебя, None.»
    ``success=False`` — чтобы адаптер поставил ``is_error`` и модель увидела текст ошибки.
    Переименование без нового имени не публикуется: no-op rename — не запись.
    """
    shown = (old_name or "").strip()
    data = {"status": "rejected", "reason": "name_required", "error": "name_required"}
    if shown:
        data["old_name"] = shown
    return MCPToolResult(success=False, data=data, message=_NAME_REQUIRED_TEXT, error=_NAME_REQUIRED_TEXT)


def _rename_source(old_name: str | None) -> str | None:
    """Имя профиля, который просят переименовать (``register_speaker(old_name=…)``), или ``None``: пусто, литерал
    ``null``/``none`` и однобуквенное «имя» переименованием не считаются (Issue #1101) - одно правило для публикации
    :meth:`RegisterSpeakerTool._publish_rename` и гейта :func:`rename_gate`."""
    old_clean = (old_name or "").strip()
    if old_clean.lower() in {"", "null", "none"} or len(old_clean) < 2:
        return None
    return old_clean


def voice_already_named(name: str | None, known_speaker_name: str | None) -> bool:
    """Голос фразы уверенно узнан под именем ``name`` - переименовывать по ``old_name`` нечего (М10 n723, 04.11).

    Живой случай: Нину переименовали в Тамару (n722, #4054), на «как меня зовут?» модель позвала
    ``register_speaker(name='Тамара', old_name='Нина')``; :func:`rename_gate` сравнил ``old_name`` с голосом и
    ответил «по голосу ты другой человек» - неправда: голос тот же, профиль уже «Тамара». Падеж не важен (``name_key``)."""
    known = name_key(known_speaker_name)
    return bool(known) and name_key(name) == known


def rename_gate(
    old_name: str,
    name: str | None,
    self_intro_name: str | None,
    known_speaker_name: str | None,
) -> str | None:
    """Issue #4095 — можно ли переименовать профиль ``old_name`` в ``name`` (``register_speaker(old_name=…)``).

    ``None`` — переименовываем как раньше. Иначе код причины (ключ фразы кода ``identity.rejected.<код>``):

    * ``"not_own_profile"`` — голос уверенно узнан как ``known_speaker_name``, а ``old_name`` — другой профиль:
      «зови меня Тамара» голосом Нины не переименует профиль Саши.
    * ``"not_self_introduction"`` — профиль голоса свой, а новое имя человек себе не называл: то же правило, что у
      регистрации (:func:`register_speaker_gate`), одно знание. «Запомни, что Саша любит чай» голосом Нины не сделает
      Нину Сашей.

    Граница та же, что у регистрации: голос не узнан уверенно (``known_speaker_name=None``) или хода нет (Telegram,
    синтетика) — гейт молчит, поправка «я не X, я Y» работает как раньше; пустое новое имя ничего не переименовывает.
    """
    known = name_key(known_speaker_name)
    if not known or not name_key(name):
        return None
    if name_key(old_name) != known:
        return "not_own_profile"
    return register_speaker_gate(name, self_intro_name, None, known_speaker_name)


def register_speaker_gate(
    name: str,
    self_intro_name: str | None,
    intro_registered: bool | None,
    known_speaker_name: str | None,
) -> str | None:
    """Issue #2925 — можно ли публиковать ``register_speaker(name)``.

    ``None`` — публикуем как раньше. Иначе код причины:

    * ``"intro_already_sent"`` — человек назвал себя в реплике, и робот
      уже сам отправил регистрацию по этой реплике
      (``dialogue_node._register_self_intro``). Второй запрос с той же
      фразой — дубль эталона (или второй профиль, если LLM исказила имя).
    * ``"not_self_introduction"`` — человек себя НЕ называл, голос уверенно
      узнан как ``known_speaker_name``, а LLM регистрирует ДРУГОЕ имя.
      Живой случай: «запомни про меня: Дарья болит за Спартак» (ослышка
      STT «Борис болеет»), голос Борис 0.796 → третий профиль «Дарья».

    Граница: без контекста хода (Telegram, синтетический ход, старый
    dialogue_node) все три аргумента ``None`` — гейт молчит. Не узнанный
    уверенно голос (``known_speaker_name=None``) тоже не блокируется: ответ
    одним именем на «как тебя зовут?» — законная регистрация, а конфликт
    с похожим голосом разбирает ADR-0127/#2828.
    """
    if intro_registered and self_intro_name:
        return "intro_already_sent"
    known = name_key(known_speaker_name)
    if not known or name_key(name) == known:
        return None
    if self_intro_name and name_key(self_intro_name) == name_key(name):
        return None
    return "not_self_introduction"


def register_events(node) -> OwnerEvents:
    """Ожидания ack регистрации на ноду (#3793): ``SpeakerResult`` registered/register_error по ``utterance_id``;
    последние исходы помнятся — регистрацию по представлению шлёт ``dialog_node`` раньше вызова тула."""
    from rob_box_dialog_msgs.msg import SpeakerResult

    acks = (SpeakerResult.EVENT_REGISTERED, SpeakerResult.EVENT_REGISTER_ERROR)
    return owner_events(node, "register_speaker", lambda: OwnerEvents(
        node, SpeakerResult, SPEAKER_RESULT_TOPIC, key_of=lambda m: m.utterance_id,
        accept=lambda m: m.event in acks and bool(m.utterance_id), remember=32))


def register_deadline_s() -> float:
    """Дедлайн исхода регистрации — дедлайн класса ``register_speaker`` из ``knowledge`` (одна таблица, §5.1)."""
    from rob_box_dialog import knowledge as kn

    return float(kn.ACTION_CLASSES[kn.TOOL_CLASSES["register_speaker"]].timeout_s)


def register_outcome(event) -> tuple:
    """``SpeakerResult`` → ``(status, reason)``: registered — ``done`` («уже знаю» — причина ``already_known``; голос
    фразы уверенно узнан под другим именем и профиль переименован, ``new_name`` — ``renamed``: «мы знакомы», #4054),
    register_error — ``rejected`` с кодом ошибки владельца, нет события — ``timeout``."""
    if event is None:
        return "timeout", None
    if event.event == event.EVENT_REGISTER_ERROR:
        return "rejected", event.error or "error"
    if event.already_known:
        return "done", "already_known"
    return "done", ("renamed" if event.new_name else None)


def register_phrase(status: str, reason, name: str):
    """Фраза исхода — каталог ``phrases/ru.yaml`` тем же ключом, что строит ``respond`` (код, не LLM)."""
    from rob_box_dialog import knowledge as kn
    from rob_box_dialog import phrases
    from rob_box_dialog.respond import ActionResult, phrase_key

    result = ActionResult(turn_id="", epoch=0, agent="personality", tool="register_speaker",
                          cls=kn.TOOL_CLASSES["register_speaker"], status=status, reason=reason)
    key = phrase_key(result)
    return None if key is None else phrases.text(key, name=name)


# Список поддерживаемых TTS-провайдеров для переключения (issue #1765).
# Совпадает с ключами tts_voice_registry.PROVIDER_VOICES (сверку держит тест).
# Используется как enum в ToolSpec и
# при валидации пользовательского ввода (отсекаем опечатки типа
# «yandeх» / «minimax-tts» / «Яндекс» — LLM получит provider_unknown).
# «chimera» (#5492) — Химера, свой голосовой движок робота: звучит только по просьбе, запасной не бывает.
SUPPORTED_TTS_PROVIDERS: tuple[str, ...] = ("yandex", "minimax", "silero", "chimera")


def _normalise_provider_name(raw: str | None) -> str:
    """Нормализовать имя провайдера: trim + lowercase.

    Принимает строки в любом регистре («Yandex», «Яндекс», « MINIMAX »),
    возвращает lowercase («yandex», «minimax»). Кириллицу не транслитерирует:
    «яandex» останется «яandex» и провалится валидацию в execute().
    """
    return (raw or "").strip().lower()


def _validate_provider(raw: str | None) -> tuple[str | None, str | None]:
    """Валидация имени провайдера для set_voice/set_tts_provider.

    Returns:
        ``(provider, error)`` — ровно одно из двух не-None:
        * ``(provider, None)`` — валидно;
        * ``(None, "<error_code>")`` — невалидно.
    """
    name = _normalise_provider_name(raw)
    if not name:
        return None, "provider_empty"
    if name not in SUPPORTED_TTS_PROVIDERS:
        return None, "provider_unknown"
    return name, None


class SetVoiceTool(MCPTool):
    """Issue #1219 — персистентный выбор голоса TTS (Q7/Q11, issue #1765).

    LLM вызывает этот tool когда пользователь просит «говори голосом X»
    или когда хочет сменить голос на диалог (например, рассказывать
    сказку от разных лиц). Голос хранит и применяет tts_node (``VoiceOwner``,
    переживает рестарт); тул просит и ждёт ``SpeechEvent voice_changed``,
    следующий ``speak_text`` без voice= говорит установленным голосом.

    Опциональный параметр ``provider`` (issue #1765): если задан, бот
    СНАЧАЛА переключает активного TTS-провайдера (yandex ↔ minimax ↔
    silero), затем валидирует голос против списка НОВОГО провайдера и
    сохраняет. Это закрывает баг «юзер сказал «Яндекс Артём», бот
    ответил «нет такого голоса», хотя Артём — yandex-голос, а активный
    был minimax». После успеха tool публикует ``/voice/tts/set_provider``
    (JSON {"provider", "voice"}); tts_node подписан и обновляет свой
    provider_chain + provider_dead_until, перепубликовывает
    ``/voice/tts/provider_state`` — dialog_node/mcp_server увидят
    нового провайдера в ``[TTS]`` строке LLM-контекста.

    Контракт (docs/design/LLM_VOICE_SELECTION_PROPOSAL.md, issue #1765):
    ``{"tool": "set_voice", "params": {"voice": "artem"}}``
    → ``{"status": "ok", "voice_set": "artem", "provider": "yandex", ...}``

    ``{"tool": "set_voice", "params": {"voice": "artem", "provider": "yandex"}}``
    → ``{"status": "ok", "voice_set": "artem", "provider": "yandex",
       "provider_switched": true, ...}``
    """

    #: SpeechEvent voice_changed владельца голоса (voice_request)
    event_source = "/voice/speech/event"

    def __init__(self, node):
        super().__init__(node)

    @property
    def name(self) -> str:
        return "set_voice"

    @property
    def description(self) -> str:
        return (
            "Сменить голос робота НАСОВСЕМ (персистентно, пока не сменят) — только когда человек сам "
            "просит сменить голос: (1) «говори голосом X» — передай voice=X; (2) «верни обычный голос» "
            "— передай voice=default (провайдера и голос подставит код); (3) юзер "
            "просит голос с КОНКРЕТНОГО провайдера («Яндекс Артём», «Yandex "
            "anton») — передай voice=... И provider='yandex'; (4) «говори химерой» — Химера, "
            "свой голосовой движок робота: voice=chimera_male (или chimera_female, chimera_child) "
            "И provider='chimera'. "
            "Доступные голоса перечислены в контексте: [TTS] voices=... "
            "Голоса персонажей сказки — параметр voice у speak_text (только эта реплика), не set_voice. "
            "Фразу о смене голоса робот говорит сам."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="voice",
                type="string",
                description=(
                    "Имя голоса для установки (из списка [TTS] voices=...). "
                    "Например: alena, zahar, jane (Yandex); Russian_ReliableMan, "
                    "Russian_BrightHeroine (MiniMax); aidar, baya (Silero); "
                    "chimera_male, chimera_female, chimera_child (Химера)."
                ),
                required=True,
            ),
            MCPToolParameter(
                name="provider",
                type="string",
                description=(
                    "Опциональный TTS-провайдер («yandex» | «minimax» | "
                    "«silero» | «chimera»). Если задан — бот СНАЧАЛА переключает "
                    "провайдера, потом валидирует voice против голосов "
                    "НОВОГО провайдера. Используй когда юзер просит голос "
                    "по имени, привязанному к конкретному провайдеру "
                    "(«Яндекс Артём», «Yandex anton»), а в [TTS] provider: "
                    "сейчас другой провайдер."
                ),
                required=False,
                enum=list(SUPPORTED_TTS_PROVIDERS),
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: выбор голоса TTS. В slice_policy.yaml
        # tool ``set_voice`` принадлежит ОБОИМ срезам ``personality`` и
        # ``operator.speech`` (намеренное пересечение: и личность, и
        # оператор используют один и тот же туул). Здесь фиксируем
        # ``personality`` как «домашний» срез — sender-ы сами проверяются
        # в ToolSliceAuthority.is_allowed.
        return "personality"

    @property
    def execution_type(self):
        from ..base import ToolExecutionType

        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def _operator_voice(self, voice: str) -> MCPToolResult:
        """Голос просит ТАРС (подписанный ``sender`` - :data:`OPERATOR_SENDER`): это его голос, не голос робота."""
        result = _operator_voice_request(self.node, voice)
        self.log_info(f"[set_voice] agent=operator voice={voice!r} status={result.data.get('status')}")
        return result

    def _already_default(self, provider: str, voice: str) -> bool:
        """Робот уже говорит голосом по умолчанию (фактическое состояние ``tts_node``, не догадка)."""
        node = self.node
        if getattr(node, "actual_tts_provider", None) != provider:
            return False
        return (getattr(node, "actual_tts_voice", None) or default_voice_for(provider)) == voice

    def execute(self, voice: str, provider: str = "") -> MCPToolResult:
        """Установить голос (опционально — переключить провайдера).

        Args:
            voice: имя голоса. Обязательно, не пустое.
            provider: опциональное имя TTS-провайдера (yandex/minimax/
                silero). Если задано и отличается от активного — сначала
                переключает провайдера, потом валидирует voice.
        """
        voice_clean = (voice or "").strip()
        if not voice_clean:
            return MCPToolResult(
                success=False,
                error="voice_empty",
                message="Параметр voice не может быть пустым — передай имя голоса из [TTS] voices=...",
            )
        if current_sender() == OPERATOR_SENDER:
            return self._operator_voice(voice_clean)

        # Issue #1765 — опциональное переключение провайдера.
        # Валидируем параметр ДО валидации voice: если юзер указал
        # кривое имя провайдера, не сбрасываем его в активного молча —
        # возвращаем provider_unknown, LLM поправит.
        if voice_clean.lower() == VOICE_DEFAULT_ARG:
            # «Обычный голос» - голос робота по умолчанию (#3803), а не дефолт ТЕКУЩЕГО провайдера: решает код.
            provider, voice_clean = robot_default_voice()
            if self._already_default(provider, voice_clean):
                self.log_info(f"[set_voice] voice={voice_clean!r} provider={provider} status=already_default")
                return MCPToolResult(
                    success=True,
                    data=outcome_data(VoiceOutcome("already_default", voice_clean, voice_clean, provider)),
                    message="Голос и так обычный: менять нечего.",
                )
        requested_provider, refusal = _requested_provider(provider)
        if refusal is not None:
            return refusal

        # Активный провайдер — как в speak_text (фактический от tts_node
        # после фолбека, иначе mcp_server param tts_provider).
        active_provider = _active_tts_provider(self.node)
        # Провайдер, относительно которого валидируем voice: если
        # requested_provider задан И отличается от активного — после
        # переключения будет он; иначе — активный.
        target_provider = requested_provider or active_provider
        provider_switched = bool(
            requested_provider and requested_provider != active_provider
        )

        # Голос хранит и применяет tts_node (VoiceOwner): просим и ждём SpeechEvent voice_changed (PR-4 ч.3). Тул молчит:
        # фразу об исходе («Говорю голосом X» / «Голос X недоступен, остаюсь на Y») строит диалог по данным результата
        # (knowledge.VOICE_DONE, ADR-0148) - одна фраза на ход, вместе с фразой сброса тона у «обычного голоса».
        outcome = voice_requests(self.node).request(voice_clean, requested_provider or "")
        # Формат строки читают e2e-скрипты (voice_changed: голос != default): голос здесь - ПРИМЕНЁННЫЙ.
        shown = outcome.provider or target_provider
        self.log_info(
            f"[set_voice] voice={(outcome.applied or voice_clean)!r} provider={shown} "
            f"default={default_voice_for(shown)} switched={provider_switched} status={outcome.status}"
        )
        return MCPToolResult(
            success=outcome.status == "applied",
            data={
                **outcome_data(outcome),
                "voice_requested": voice_clean,
                "provider": outcome.provider or target_provider,
                "previous_provider": active_provider if provider_switched else None,
                "provider_switched": provider_switched,
                "available": voices_for(outcome.provider or target_provider),
            },
            message=_outcome_message(outcome),
        )


def _requested_provider(provider: str):
    """Параметр ``provider`` тула -> ``(провайдер или None, отказ или None)``: пустая строка — пользовательское «не
    указывать», не ошибка; неизвестное имя — отказ ``provider_unknown`` (молча в активного не сбрасываем)."""
    name, error = _validate_provider(provider)
    if error == "provider_unknown":
        return None, MCPToolResult(
            success=False,
            data={"error": "provider_unknown", "requested": provider, "supported": list(SUPPORTED_TTS_PROVIDERS)},
            message=f"Провайдер '{provider}' не поддерживается. Допустимые: {', '.join(SUPPORTED_TTS_PROVIDERS)}.",
        )
    return (None if error else name), None


def _operator_voice_request(node, voice: str) -> MCPToolResult:
    """Голос ТАРС (голоса по агенту, слово владельца 15.12.2026): просьба владельцу голоса с ``agent=operator``.

    Голос робота не меняется. «Обычный голос» у ТАРС - снять свой выбор (пустой голос): ТАРС снова говорит голосом
    робота. Провайдера ТАРС не переключает - реплики у всех одной цепочкой, голос ищется у звучащего."""
    asked = "" if voice.lower() == VOICE_DEFAULT_ARG else voice
    outcome = voice_requests(node).request(asked, "", agent="operator")
    provider = outcome.provider or _active_tts_provider(node)
    return MCPToolResult(
        success=outcome.status == "applied",
        data={**outcome_data(outcome), "voice_requested": voice, "provider": provider, "agent": "operator",
              "provider_switched": False, "available": voices_for(provider)},
        message=_outcome_message(outcome),
    )


class SetTtsProviderTool(MCPTool):
    """Issue #1765 — переключение активного TTS-провайдера.

    LLM вызывает этот tool когда юзер просит СМЕНИТЬ провайдера целиком
    без явного голоса («давай говорить Яндексом», «переключись на
    MiniMax», «давай через Silero — без сети»). Использует дефолтный
    голос нового провайдера (``yandex→anton``, ``minimax→male-qn-qingse``,
    ``silero→aidar``). Для смены голоса ВНУТРИ провайдера — используй
    ``set_voice``.

    Контракт:
    ``{"tool": "set_tts_provider", "params": {"provider": "yandex"}}``
    → ``{"status": "ok", "provider": "yandex", "default_voice": "anton"}``
    """

    #: SpeechEvent voice_changed владельца голоса (voice_request)
    event_source = "/voice/speech/event"

    def __init__(self, node):
        super().__init__(node)

    @property
    def name(self) -> str:
        return "set_tts_provider"

    @property
    def description(self) -> str:
        return (
            "Переключить активного TTS-провайдера (yandex ↔ minimax ↔ "
            "silero ↔ chimera). Используй когда юзер просит СМЕНИТЬ ПРОВАЙДЕРА "
            "целиком: «давай говорить Яндексом», «переключись на "
            "MiniMax», «через Silero — без интернета», «говори Химерой». Голос будет "
            "дефолтным для нового провайдера. Для смены голоса внутри "
            "текущего провайдера — используй set_voice(voice=...)."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="provider",
                type="string",
                description=(
                    "Имя TTS-провайдера: «yandex» | «minimax» | «silero» | «chimera»."
                ),
                required=True,
                enum=list(SUPPORTED_TTS_PROVIDERS),
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: см. SetVoiceTool — пересечение
        # ``personality`` / ``operator.speech``. Фиксируем ``personality``.
        return "personality"

    @property
    def execution_type(self):
        from ..base import ToolExecutionType

        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, provider: str) -> MCPToolResult:
        target_provider, prov_err = _validate_provider(provider)
        if prov_err == "provider_empty":
            return MCPToolResult(
                success=False,
                error="provider_empty",
                message=(
                    "Параметр provider обязателен. "
                    f"Допустимые: {', '.join(SUPPORTED_TTS_PROVIDERS)}."
                ),
            )
        if prov_err == "provider_unknown":
            return MCPToolResult(
                success=False,
                data={
                    "error": "provider_unknown",
                    "requested": provider,
                    "supported": list(SUPPORTED_TTS_PROVIDERS),
                },
                message=(
                    f"Провайдер '{provider}' не поддерживается. "
                    f"Допустимые: {', '.join(SUPPORTED_TTS_PROVIDERS)}."
                ),
            )

        # target_provider строго not-None после _validate_provider.
        assert target_provider is not None  # noqa: S101 — invariant
        active_provider = _active_tts_provider(self.node)
        if target_provider == active_provider:
            # Уже на нужном — no-op, но не ошибка: LLM мог перепутать
            # активного. Возвращаем текущее состояние, чтобы LLM не
            # крутил ретраи.
            # Слоты фразы («Я уже говорю через Яндекс.») - тот же ``outcome_data``, что у остальных исходов: название
            # провайдера из каталога, а не id латиницей.
            return MCPToolResult(
                success=True,
                data={
                    **outcome_data(VoiceOutcome("noop", "", "", target_provider)),
                    "default_voice": default_voice_for(target_provider),
                    "provider_switched": False,
                    "noop": True,
                },
                message=(
                    f"Провайдер уже '{target_provider}', переключение "
                    f"не требуется."
                ),
            )

        # Провайдера переключает владелец голоса (tts_node); пустой голос = дефолт нового провайдера. Исход - событие.
        outcome = voice_requests(self.node).request("", target_provider)
        self.log_info(
            f"[set_tts_provider] provider={target_provider!r} -> {outcome.status} "
            f"applied={outcome.applied!r} previous={active_provider!r}"
        )
        return MCPToolResult(
            success=outcome.status == "applied",
            data={
                **outcome_data(outcome),
                "provider": outcome.provider or target_provider,
                "previous_provider": active_provider,
                "provider_switched": True,
            },
            message=_outcome_message(outcome),
        )


def _outcome_message(outcome: VoiceOutcome) -> str:
    """Короткий итог смены голоса для журнала вызова тула: факт без озвучки (фразу говорит диалог по данным)."""
    if outcome.status == "applied":
        return f"Голос {outcome.applied} ({outcome.provider}) установлен."
    if outcome.status == "timeout":
        return "Владелец голоса не подтвердил смену: неизвестно, какой голос сейчас."
    return f"Голос {outcome.requested or '?'} не применён: {outcome.reason or outcome.status}."


class ListTtsVoicesTool(MCPTool):
    """Issue #1765 — список голосов TTS по провайдеру (или всех).

    LLM вызывает когда юзер спрашивает «какие голоса есть на Яндексе?»,
    «какие у тебя есть голоса?», «а какие голоса у MiniMax?». Возвращает
    JSON-список. По умолчанию — голоса АКТИВНОГО провайдера; для
    кросс-провайдерного запроса — передай provider='yandex' /
    'minimax' / 'silero'.

    Контракт:
    ``{"tool": "list_tts_voices"}``
    → ``{"providers": [{provider, voices_count, active, samples}], "provider": "<active>", "default_voice": ...}``
    ``{"tool": "list_tts_voices", "provider": "yandex"}``
    → ``{"voices": [...], "provider": "yandex", "default_voice": "<...>"}``
    """

    @property
    def name(self) -> str:
        return "list_tts_voices"

    @property
    def description(self) -> str:
        return (
            "Голоса TTS. Без аргументов — обзор: провайдеры, сколько голосов у "
            "каждого и по паре характерных (отвечай кратко, не перечисляй всё). "
            "С аргументом provider — полный список голосов конкретного провайдера "
            "(«какие голоса есть на Яндексе?» → provider='yandex'). "
            "Используй когда юзер спрашивает «какие у тебя голоса?» / "
            "«а на yandex какие?»."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="provider",
                type="string",
                description=(
                    "Опциональный TTS-провайдер («yandex» | «minimax» | "
                    "«silero» | «chimera»). Без аргумента — активный провайдер."
                ),
                required=False,
                enum=list(SUPPORTED_TTS_PROVIDERS),
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: см. SetVoiceTool — пересечение.
        return "personality"

    @property
    def execution_type(self):
        from ..base import ToolExecutionType

        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, provider: str = "") -> "MCPToolResult":
        # Валидация (silent для пустой строки — берём активного).
        target_provider, prov_err = _validate_provider(provider)
        if prov_err == "provider_unknown":
            return MCPToolResult(
                success=False,
                data={
                    "error": "provider_unknown",
                    "requested": provider,
                    "supported": list(SUPPORTED_TTS_PROVIDERS),
                },
                message=(
                    f"Провайдер '{provider}' не поддерживается. "
                    f"Допустимые: {', '.join(SUPPORTED_TTS_PROVIDERS)}."
                ),
            )
        explicit = target_provider is not None
        if target_provider is None:
            # Пустая строка → активный провайдер.
            target_provider = _active_tts_provider(self.node)
        assert target_provider is not None  # noqa: S101 — invariant
        default_voice = default_voice_for(target_provider)
        if not explicit:
            # Обзор (#3883): провайдеры → сколько голосов → по одному характерному. Полный список ids не отдаём:
            # из него модель читала речь на 340 символов; нужный провайдер — повторный вызов с provider.
            overview = providers_overview(target_provider)
            return MCPToolResult(
                success=True,
                data={"provider": target_provider, "default_voice": default_voice, "providers": overview},
                message=(
                    "Голоса по провайдерам: "
                    + "; ".join(f"{o['provider']} — {o['voices_count']}" for o in overview)
                    + f". Сейчас говорю через '{target_provider}'. Ответь кратко: числа и пару имён из samples."
                ),
            )
        voices = voices_for(target_provider)
        names = {info["voice_id"]: info["display_name"] for info in voices_info_for(target_provider)}
        return MCPToolResult(
            success=True,
            data={
                "provider": target_provider,
                "voices": voices,
                "names": names,  # id -> русское имя каталога (#4086): голос можно называть и им, id найдёт код
                "default_voice": default_voice,
            },
            message=(
                f"Провайдер '{target_provider}': {len(voices)} голосов, "
                f"дефолтный '{default_voice}'."
            ),
        )
