"""Сухой стенд хода v2: настоящий ``TurnEngine`` без ROS и без робота (эпик #3683, карточка #3906).

Робот — узкое место: акт марафона идёт 5–15 мин, деплой выбивает стенд на 15–40 мин. Этот модуль прогоняет текст
реплики теми же функциями, что на роботе: ``address.decide_in_session`` (вейк, бэклог) → ``TurnEngine.run``
(Tier-1 / команда LLM → исполнение → фраза кода) → окно озвученного. Настоящими остаются: грамматика и адресация,
сессия, бэклог с авторством, срез тулов, цепочка LLM с мостом команд (``dialog_v2_ports.assemble_llm``), исполнитель
действий (``V2Ports`` + ``Executor``), тулы памяти (``rob_box_mcp_tools.tools.memory`` поверх настоящего
``VoiceMemory`` во временной e2e-БД), раздел ``speaker_memory`` хода (настоящий ``SpeakerMemory`` хоста, #3919), путь
пения и правки музыки до модели (``SingRouteHost``, #4079, #4029: «спой», «ускорь», «добавь баса» решает код).

Фейковые владельцы, которые отвечают событием сразу (:class:`FakeTools`, :class:`FakeSpeech`, :class:`FakeSpeakers`,
:class:`FakePlayer`, :class:`FakeLibrary`, :meth:`DryPorts.perform`): речь, музыка (дека, сет, библиотека),
выступление, голос/темп/громкость, лицо, биометрия диктора, статус робота, интернет. Что они знают о мире — таблицей здесь; в
отчёт каждого шага попадает, каких владельцев ход коснулся (``DryStand.touched``). Лог шага (:class:`StepLog`) — в
форматах строк живого робота (источники указаны у каждой строки): по нему работает та же
``e2e_tool_match.step_verdict``, что у ``check_acceptance`` на стенде.

Чего стенд не видит по построению: STT (опечатки распознавания, «Робби»), настоящая биометрия, звук, тайминги
перебивания, гонки ROS. Такие шаги помечает ``dry_marathon.classify_step``.

Вариант понимания (карточка #4163, :mod:`understanding_variants`): ``DryStand(variant="A"|"B"|"C")`` на время реплики
подменяет в движке Tier-1 и срез тулов - кто понимает фразу, код по словам (A) или модель (B, C). Боевой код не тронут.
"""

from __future__ import annotations

import importlib
import importlib.metadata
import importlib.util
import json
import re
import sys
import tempfile
import types
import uuid
from dataclasses import dataclass, field, replace
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Set, Tuple

REPO = Path(__file__).resolve().parents[2]
#: Пакеты ``src/<пакет>/<пакет>``: свои, а не editable-установка основного чекаута (в worktree она старая).
_SRC = REPO / "src"
#: Ядро диалога одним пакетом — репозиторий krikz/rob_box_dialog_core, тег из Dockerfile голоса (ADR-0167, #4932).
CORE_DIST = "rob-box-dialog-core"


def core_installed() -> bool:
    """Ядро поставлено пакетом (``pip install "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@<тег>"``):
    стенд и консоль берут его, а не ``src/``."""
    try:
        importlib.metadata.distribution(CORE_DIST)
    except importlib.metadata.PackageNotFoundError:
        return False
    return True


def ensure_paths() -> None:
    """Без поставленного ядра - положить пакеты репозитория первыми в ``sys.path`` (без ROS: сообщения
    ``rob_box_dialog_msgs`` не нужны). Ядро поставлено - путь не трогаем: импорт идёт из пакета. Тулы MCP
    (:func:`load_tool_module`) - хост робота, не ядро: их стенд всегда читает из ``src/``."""
    if core_installed():
        return
    for pkg in sorted(_SRC.iterdir()) if _SRC.is_dir() else ():
        if (pkg / pkg.name).is_dir() and str(pkg) not in sys.path:
            sys.path.insert(0, str(pkg))


ensure_paths()
sys.path.insert(0, str(Path(__file__).resolve().parent))

import e2e_db  # noqa: E402
import understanding_variants as uv  # noqa: E402
from rob_box_core.speaker_wire import SOURCE_ENROLL  # noqa: E402
from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog.address import (  # noqa: E402
    BARE_WAKE, Addressed, NotAddressed, decide_in_session, heard_from, log_label,
)
from rob_box_dialog.backlog import Backlog  # noqa: E402
from rob_box_dialog.e2e_events import inside_robot_data, open_events  # noqa: E402
from rob_box_dialog.memory import profiled_person  # noqa: E402
from rob_box_dialog.music_state import MusicStateMemory  # noqa: E402
from rob_box_dialog.profile import load_profile  # noqa: E402
from rob_box_dialog.prompts import personality_prompt  # noqa: E402
from rob_box_dialog.session import MusicStateRef, Session  # noqa: E402
from rob_box_dialog.speaker_adapter import speaker_ref, voice_tag  # noqa: E402
from rob_box_dialog.track_ref import LAST_GENERATED, REF_ARG  # noqa: E402
from rob_box_dialog.turn import ASK_MARK, LOG_MARK, TurnEngine, host_sections, settle  # noqa: E402
from rob_box_llm.provider import ToolResult  # noqa: E402
from rob_box_music import knowledge as music_kn  # noqa: E402
from rob_box_music import track_edit  # noqa: E402
from rob_box_music.choice import DeterministicChooser  # noqa: E402
from rob_box_music.next_track import next_route  # noqa: E402
from rob_box_music.render_mode import render_route  # noqa: E402
from rob_box_mcp_tools.tool_outcome import tool_outcome_line  # noqa: E402
from rob_box_mcp_tools.voice_request import VoiceOutcome, outcome_data  # noqa: E402
from rob_box_dialog_host.dialog_v2_ports import CallCounter, V2Ports  # noqa: E402
from rob_box_dialog_host.media_phrases import library_delete_question_text, library_delete_text  # noqa: E402
from rob_box_dialog_host.music_player_state import build_music_state_payload, parse_music_state  # noqa: E402
from rob_box_dialog_host.speaker_memory import SpeakerMemory  # noqa: E402
from rob_box_dialog_host.voice_memory import VoiceMemory  # noqa: E402
from rob_box_dialog_host.tts_voice_registry import (  # noqa: E402
    ROBOT_DEFAULT_PROVIDER, default_voice_for, providers_overview, robot_default_voice, voice_id_by_name, voices_for,
)

#: Профиль продукта робота (ADR-0167 Ш1б): стенд робота без него не стартует - нейтральные умолчания ядра (вейк
#: выключен, адресовано всё) спрятали бы ошибку адресации, которую стенд и должен ловить.
ROBOT_PROFILE = REPO / "docker" / "sound" / "config" / "assistant.yaml"


def robot_wake() -> List[str]:
    """Вейки личности из профиля робота (:data:`ROBOT_PROFILE`); нет или битый профиль - ``ProfileError``."""
    return list(load_profile(ROBOT_PROFILE).wake_personality)


def robot_owners() -> Tuple[str, ...]:
    """Владельцы тулов из профиля робота (ADR-0167 Ш1в): срез тулов стенда - как у ``dialog_node``."""
    return load_profile(ROBOT_PROFILE).owners


def robot_prompt() -> str:
    """Промпт Личности робота без правил знания: основа ядра с персоной профиля робота (ADR-0167 Ш1б-3), как у
    ``dialog_node``; нет или битый профиль - ``ProfileError``."""
    return personality_prompt(load_profile(ROBOT_PROFILE).persona)


#: Скорость речи человека/робота для модели времени, символов в секунду (живой замер ≈ 13–16).
SPEECH_CPS = 14.0
#: Пауза харнесса между шагами, с: шаг ждёт конца речи робота + паузу. Фраза в бэклог ждёт только маркер бэклога: по
#: живому прогону акта 3 (run 39910805388) шаги ``expect: backlog`` идут с периодом ≈ 18 с при 6–8 с звука фразы.
STEP_GAP_S = 3.0
BACKLOG_GAP_S = 8.0
#: Ночь, мастерская: точка отсчёта фейковых часов (местное время робота).
NIGHT_START = datetime(2026, 10, 24, 1, 40, 0)


class FakeClock:
    """Часы сессии и бэклога: время идёт по модели шагов (речь, паузы), а не по стене — TTL и окна честны."""

    def __init__(self, start: datetime = NIGHT_START) -> None:
        self._t = start.timestamp()

    def now(self) -> float:
        return self._t

    def advance(self, seconds: float) -> float:
        self._t += max(0.0, seconds)
        return self._t

    def wall(self) -> datetime:
        return datetime.fromtimestamp(self._t)


class LiveClock(FakeClock):
    """Часы консоли: время суток для человека - настоящее (``get_current_time`` не врёт про «час сорок ночи»), а
    сессия и бэклог идут по той же модели времени, что и в марафоне (речь и паузы), от настоящего «сейчас»."""

    def __init__(self) -> None:
        super().__init__(datetime.now())

    def wall(self) -> datetime:
        return datetime.now().astimezone()


@dataclass
class StepLog:
    """Лог одного шага в форматах строк живого робота; харнесс сверяет шаг по нему."""

    lines: List[str] = field(default_factory=list)

    def add(self, line: str) -> None:
        self.lines.extend(str(line).splitlines() or [""])

    @property
    def text(self) -> str:
        return "\n".join(self.lines)


class _EngineLog:
    """``logging.Logger``-подобный приёмник для ``TurnEngine`` и моста команд: строки идут в лог текущего шага."""

    def __init__(self, sink: Callable[[str], None]) -> None:
        self.info = self.warning = self.error = sink


class _NodeLogger:
    def __init__(self, sink: Callable[[str], None]) -> None:
        self.info = self.warn = self.warning = self.error = self.debug = sink


class _FakeRosNode:
    """Минимум ноды для тулов MCP: логгер и ``voice_memory`` (tools/memory.py читает только их)."""

    def __init__(self, sink: Callable[[str], None], memory: VoiceMemory) -> None:
        self._logger = _NodeLogger(sink)
        self.voice_memory = memory

    def get_logger(self) -> _NodeLogger:
        return self._logger


def host_package(name: str) -> str:
    """``rob_box_mcp_tools.<name>`` хоста из ``src/``: пакет-заглушка с ``__path__``, модули в нём — настоящие. В пакете ядра
    лежит не весь ``rob_box_mcp_tools``, а ``tools/__init__`` тянет rclpy через navigation."""
    full = f"rob_box_mcp_tools.{name}"
    if full not in sys.modules:
        stub = types.ModuleType(full)
        stub.__path__ = [str(_SRC / "rob_box_mcp_tools" / "rob_box_mcp_tools" / name)]
        sys.modules[full] = stub
    return full


def load_tool_module(module: str) -> types.ModuleType:
    return importlib.import_module(f"{host_package('tools')}.{module}")


def load_memory_tools() -> types.ModuleType:
    return load_tool_module("memory")


def load_sing_host() -> types.ModuleType:
    """``rob_box_mcp_tools.engine.sing_route`` - настоящий путь пения и правки музыки (#4079, #4029), как у ``dialog_node``.
    Имена пьес он читает грамматикой голоса, а ``rob_box_voice`` в пакете ядра нет - берём из ``src/``."""
    if importlib.util.find_spec("rob_box_voice") is None:
        sys.path.append(str(_SRC / "rob_box_voice"))
    host_package("core")
    return importlib.import_module(f"{host_package('engine')}.sing_route")


# ── Биометрия диктора (фейк) ──────────────────────────────────────────────────────────────────────────────────────


#: Кличка профиля без имени у фейка биометрии (на роботе - ``speaker_id_node`` по эпитетам, #1787); вслух не звучит.
FAKE_EPITHET = "Гость"


class FakeSpeakers:
    """Владелец биометрии: голос синтеза (``anton``, ``ermil`` …) → результат в форме ``rob_box_core.speaker_wire``.

    Голос, впервые услышанный, — профиль без имени (#3858, как ``speaker_id_node``: ``is_known`` без имени,
    ``source=enroll`` на самой фразе; #4314 n211: без этого стенд не видел голоса, запомненного без имени); после
    ``register_speaker`` (тул вызывается во время хода) тот же профиль узнан с уверенным именем уже на СЛЕДУЮЩЕЙ
    реплике (как биометрия, которая приходит после хода). Настоящий порог 0.72 и прогрев профиля на роботе —
    акустика, здесь их нет."""

    def __init__(self) -> None:
        self._known: Dict[str, Tuple[str, str]] = {}

    def register(self, voice_id: str, name: str) -> str:
        sid = self._known.get(voice_id, (uuid.uuid4().hex[:8], name))[0]
        self._known[voice_id] = (sid, name)
        return sid

    def forget(self, speaker_id: str) -> bool:
        """«Забудь меня»: профиль стёрт, следующая фраза этого голоса - незнакомца; был ли он."""
        voices = [voice for voice, (sid, _name) in self._known.items() if sid == speaker_id]
        for voice in voices:
            del self._known[voice]
        return bool(voices)

    def result_for(self, voice_id: str) -> Dict[str, Any]:
        known = self._known.get(voice_id)
        if known is None:  # первая фраза голоса: профиль без имени заводится из неё (#3858)
            sid = self.register(voice_id, "")
            return {"is_known": True, "inconclusive": False, "speaker_id": sid, "name": None, "confidence": 0.0,
                    "epithet": FAKE_EPITHET, "source": SOURCE_ENROLL}
        sid, name = known
        if not name:
            return {"is_known": True, "inconclusive": False, "speaker_id": sid, "name": None, "confidence": 0.0,
                    "epithet": FAKE_EPITHET}
        return {"is_known": True, "inconclusive": False, "speaker_id": sid, "name": name, "confidence": 0.88}


# ── Речь (фейк) ───────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass
class Said:
    speech_id: str
    text: str
    voice: str
    turn_id: str
    epoch: int


class FakeSpeech:
    """Владелец речи: принимает реплику, пишет строки ``tts_node`` и ``speech_owner``, «озвучивает» сразу."""

    def __init__(self, emit: Callable[[str], None]) -> None:
        self._emit = emit
        self.pending: List[Said] = []
        self.all: List[Said] = []

    def say(self, turn_id: str, epoch: int, text: str, voice: Optional[str]) -> str:
        speech_id = str(uuid.uuid4())
        said = Said(speech_id, text, voice or "", turn_id, epoch)
        self.pending.append(said)
        self.all.append(said)
        # tts_node.py: f"🔊 TTS: speech_id={speech_id[:8]}, dialogue_id=…, batch=… i/n, voice=…, lang=…, text={text!r}"
        self._emit(f"🔊 TTS: speech_id={speech_id[:8]}, dialogue_id=None, batch=None 1/1, "
                   f'voice={voice or "default"}, lang=default, text={text!r}')
        return speech_id

    def settle(self, engine: TurnEngine, agent: str) -> float:
        """Реплики отзвучали: событие владельца в движок (окно озвученного — только отзвучавшее). Возвращает секунды."""
        total = 0.0
        for said in self.pending:
            engine.speech_started(said.speech_id)
            # speech_owner.py: f"🗣️ SpeechEvent {kind} speech_id={…[:8]} agent=… epoch=… text_len=… {extra}"
            self._emit(f"🗣️ SpeechEvent started speech_id={said.speech_id[:8]} agent={agent} "
                       f"epoch={said.epoch} text_len={len(said.text)} ")
            engine.speech_ended(said.speech_id, len(said.text))
            self._emit(f"🗣️ SpeechEvent finished speech_id={said.speech_id[:8]} agent={agent} "
                       f"epoch={said.epoch} text_len={len(said.text)} spoken_chars={len(said.text)}")
            total += len(said.text) / SPEECH_CPS
        self.pending.clear()
        return total


# ── Тулы (фейковые владельцы + настоящая память) ──────────────────────────────────────────────────────────────────

#: Тулы, которых у стенда нет: честный отказ ``no_fake_owner`` (а не выдуманный успех).
NO_FAKE = "no_fake_owner"
#: Какой фейковый владелец ответил на тул (для отчёта шага: на чём держится вердикт).
TOOL_OWNERS: Mapping[str, str] = {
    "get_current_time": "clock", "get_current_pose": "robot_status", "get_battery_level": "robot_status",
    "get_robot_status": "robot_status",
    "get_perception_context": "face", "play_animation": "face", "get_sound_info": "sound", "play_sound": "sound",
    "list_tts_voices": "voice", "set_voice": "voice", "set_tts_provider": "voice", "set_speed": "voice",
    "set_pitch": "voice", "set_volume": "volume", "register_speaker": "speaker",
    "get_music_state": "music", "set_music_volume": "music", "request_music": "music", "generate_music": "music",
    "dj_set": "music", "music_library": "music", "stop_music": "music", "edit_music": "music", "power_off": "power",
    "search_web": "web",
}
#: «Интернет» стенда: что находится по основе слова в запросе; остального в нём нет. Новости и рецепт придуманы - адреса
#: ``stand.invalid``. В рецепте лук: «без лука» робот обязан вспомнить сам (n908).
WEB: Mapping[str, Tuple[Mapping[str, str], ...]] = {
    "косм": (
        {"title": "Космонавты сменили батарею снаружи станции", "url": "https://stand.invalid/station",
         "text": "Двое работали в открытом космосе шесть часов. Новая солнечная батарея даёт ток."},
        {"title": "Телескоп разглядел облака у далёкой планеты", "url": "https://stand.invalid/planet",
         "text": "Облака состоят из водяного пара, до планеты сто двадцать световых лет."},
        {"title": "Ракета вывела на орбиту четыре спутника связи", "url": "https://stand.invalid/rocket",
         "text": "Запуск прошёл ночью, спутники вышли на связь."},
    ),
    "борщ": (
        {"title": "Борщ: простой рецепт", "url": "https://stand.invalid/borsch",
         "text": "Говядина 500 г, свёкла 2 шт., капуста 300 г, картофель 3 шт., лук 1 шт., морковь 1 шт., томатная паста 2 "
                 "ложки. Мясо варить полтора часа, овощи потушить и добавить, в конце чеснок."},
    ),
}


class FakeTools:
    """Исполнитель тулов хода (``V2Ports._send`` зовёт ``execute``): владельцы отвечают сразу, данные — как у настоящих
    тулов (ключи ``data`` сверены с ``rob_box_mcp_tools/tools/*``). Память — настоящие MemorySave/Search/ContextTool."""

    def __init__(self, stand: "DryStand") -> None:
        self._stand = stand
        self.calls: List[Tuple[str, Mapping[str, Any]]] = []
        self._memory_tools: Dict[str, Any] = {}
        self._delete_question = load_tool_module("confirm_question").DeleteConfirmation(stand.clock.now)

    def begin_turn(self) -> None:
        return None

    def _memory(self, name: str) -> Any:
        if not self._memory_tools:
            mod = load_memory_tools()
            node = self._stand.ros_node
            self._memory_tools = {"memory_save": mod.MemorySaveTool(node), "memory_search": mod.MemorySearchTool(node),
                                  "memory_context": mod.MemoryContextTool(node)}
            # сверка «ядро ↔ робот» грузит копию tools/memory.py из ядра (она для консоли rbx-chat), а «забудь» есть
            # только у робота
            if hasattr(mod, "MemoryForgetTool"):
                self._memory_tools["memory_forget"] = mod.MemoryForgetTool(
                    node, clock=self._stand.clock.now, owners=self._owners())
        return self._memory_tools[name]

    def _owners(self) -> Any:
        """Хозяева «забудь меня» (#7152): голос - биометрия стенда; камеры и журнала встреч у него нет."""
        return load_tool_module("forget_person").Owners(
            voice=self._stand.speakers.forget, faces=lambda _speaker_id: [], meetings=lambda _faces: 0)

    async def execute(self, call: Any) -> ToolResult:
        args = dict(call.arguments)
        self.calls.append((call.name, args))
        request_id = uuid.uuid4().hex[:8]
        # llm_adapter.py: f"📤 Отправлен запрос {request_id[:8]}: {tool_name}"
        self._stand.emit(f"📤 Отправлен запрос {request_id}: {call.name}")
        # mcp_server.py: f"📥 Запрос выполнения: {tool_name} с параметрами {parameters}"
        self._stand.emit(f"📥 Запрос выполнения: {call.name} с параметрами {args}")
        ok, data = self._dispatch(call.name, args)
        # mcp_server.py печатает song_order.tool_outcome_line (#5092): успех, ошибка или «принят, готовится». Ошибка - слова
        # отказа, если они у тула есть («Удалить «…»? Скажи «да, удаляй»»), иначе причина.
        self._stand.emit(f"📤 Публикую результат для {call.name} (request_id: {request_id})")
        self._stand.emit(tool_outcome_line(call.name, ok, data, None if ok else data.get("message") or data.get("reason")))
        return ToolResult(tool_call_id=call.id, content=json.dumps(data, ensure_ascii=False, default=str),
                          is_error=not ok, data=data)

    def _dispatch(self, name: str, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        if name in ("memory_save", "memory_search", "memory_context", "memory_forget"):
            self._stand.touch("memory")
            result = self._memory(name).execute(**args)
            data = dict(result.data or {})
            if not result.success:
                # причина тула (``no_person``, ``needs_forget_confirmation``) главнее его слов: по ней фраза отказа
                data = {"reason": (result.message or result.error or "error")[:120], **data, "status": "rejected"}
            return bool(result.success), data
        handler = getattr(self, f"_t_{name}", None)
        if handler is None:
            return False, {"status": "rejected", "reason": NO_FAKE, "tool": name}
        self._stand.touch(TOOL_OWNERS.get(name, "owner"))
        return handler(args)

    # -- чтение состояния робота (query) --------------------------------------------------------------------------

    def _t_get_current_time(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """Те же поля и та же пропись времени, что у настоящего тула (``system.GetCurrentTimeTool``: ``format_time_ru``,
        время суток по часу), от часов стенда: марафон - ночь мастерской, консоль - настоящее время."""
        system = load_tool_module("system")
        now = self._stand.clock.wall()
        weekdays = ["понедельник", "вторник", "среда", "четверг", "пятница", "суббота", "воскресенье"]
        months = ["января", "февраля", "марта", "апреля", "мая", "июня", "июля", "августа", "сентября", "октября",
                  "ноября", "декабря"]
        return True, {"time": now.strftime("%H:%M"), "date": f"{now.day} {months[now.month - 1]} {now.year}",
                      "weekday": weekdays[now.weekday()], "period": system._hour_period(now.hour),  # noqa: SLF001
                      "iso": now.isoformat(timespec="seconds"), "timezone": str(now.tzinfo or "Europe/Moscow"),
                      "formatted_time": system.format_time_ru(now)}

    def _t_get_battery_level(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"battery_level": 87.0, "warning": False}

    def _t_get_robot_status(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"position": {"x": 1.2, "y": 0.4, "yaw": 0.1}, "battery_level": 87.0, "systems": {}}

    def _t_power_off(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """Настоящий тул (``tools/power.py``), подставной агент здоровья: все три платы ответили, гасить нечего (#5396)."""
        tool = load_tool_module("power").PowerOffTool(
            self._stand.ros_node, ask=lambda ask: (200, {"off": ["main", "vision", "sound"], "silent": []}))
        result = tool.execute(**args)
        return bool(result.success), dict(result.data or {})

    def _t_get_perception_context(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"faces": [], "objects": [], "people_count": 0, "summary": "никого в кадре, мастерская, ночь"}

    def _t_get_sound_info(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        triggers = ["beep", "chime", "fanfare", "whoosh", "click", "alarm", "robot_hello", "robot_sad", "laugh"]
        return True, {"total_sounds": len(triggers), "categories": {"base": 3, "ui": 3, "robot": 3, "other": 0},
                      "all_triggers": triggers}

    def _t_list_tts_voices(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        provider = str(args.get("provider") or "")
        active = provider or self._stand.voice_provider
        if not provider:  # как у настоящего тула (#3883): обзор по провайдерам, без полного списка ids
            return True, {"provider": active, "default_voice": default_voice_for(active),
                          "providers": providers_overview(active)}
        return True, {"provider": provider, "voices": voices_for(provider),
                      "default_voice": default_voice_for(provider)}

    def _t_get_music_state(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        deck = self._stand.player.deck()
        return True, {"deck": deck, "playing": bool(deck.get("playing"))}

    def _t_play_animation(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"status": "done", "animation": args.get("name") or args.get("animation") or "idle"}

    # -- действия владельцев ------------------------------------------------------------------------------------

    def _t_register_speaker(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        name = str(args.get("name") or "").strip()
        if not name:
            return False, {"status": "rejected", "reason": "name_empty", "ask_required": True, "name": None}
        voice = self._stand.current_voice_id
        sid = self._stand.speakers.register(voice, name) if voice else ""
        # speaker_id_node.py: f"✅ Speaker '{name}' registered (id={sid[:8]})" - исход регистрации у владельца биометрии
        self._stand.emit(f"✅ Speaker '{name}' registered (id={sid[:8]})")
        return True, {"name": name, "status": "done", "reason": None, "sent_by_robot": False, "speaker_id": sid}

    def _t_get_current_pose(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"x": 1.2, "y": 0.4, "yaw": 0.1, "frame": "map"}

    def _voice_outcome(self, status: str, requested: str, applied: str, provider: str, reason: str = "",
                       ok: bool = True) -> Tuple[bool, Dict[str, Any]]:
        """Исход смены голоса, как у тула: строка лога и данные исхода (``voice_request.outcome_data``); тул не говорит -
        фразу строит диалог по этим данным (``knowledge.VOICE_DONE``)."""
        stand = self._stand
        # dialogue.py (SetVoiceTool): f"[set_voice] voice={…!r} provider={…} default={…} switched=… status=…"
        stand.emit(f"[set_voice] voice={applied!r} provider={provider} default={default_voice_for(provider)} "
                   f"switched={provider != stand.voice_provider} status={status}")
        data = {**outcome_data(VoiceOutcome(status, requested, applied, provider, reason)),
                "available": voices_for(provider)}
        return ok, data

    def _t_set_voice(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        stand = self._stand
        voice = str(args.get("voice") or "").strip()
        if not voice:
            return False, {"status": "rejected", "reason": "voice_empty"}
        provider = str(args.get("provider") or stand.voice_provider)
        if voice.lower() == kn.VOICE_DEFAULT_ARG:  # «обычный голос» - голос робота по умолчанию (#3803)
            provider, voice = robot_default_voice()
            if (stand.voice_provider, stand.session.snapshot.voice.applied) in ((provider, voice), (provider, None)):
                return self._voice_outcome("already_default", voice, voice, provider)
        current = stand.session.snapshot.voice.applied or default_voice_for(stand.voice_provider)
        voice = voice_id_by_name(provider, voice) or voice  # имя каталога («Весельчак») -> id, как у владельца (#4086)
        if voice not in voices_for(provider):
            return self._voice_outcome("fallback", voice, current, stand.voice_provider, "voice_unavailable", False)
        outcome = self._voice_outcome("applied", voice, voice, provider)
        stand.voice_provider = provider
        stand.session.set_voice(voice, voice, provider)
        return outcome

    def _t_set_tts_provider(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        stand = self._stand
        provider = str(args.get("provider") or "").strip()
        if provider not in ("minimax", "yandex", "silero"):
            return False, {"status": "rejected", "reason": "provider_unknown", "requested": provider}
        stand.voice_provider = provider
        voice = default_voice_for(provider)
        stand.session.set_voice(voice, voice, provider)
        return True, outcome_data(VoiceOutcome("applied", "", voice, provider))

    def _t_set_volume(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"old_volume": 70, "new_volume": 80 if str(args.get("action")) == "louder" else 60}

    def _t_set_speed(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"old_speed": 1.0, "new_speed": 0.85 if "slow" in str(args) else 1.2}

    def _t_set_pitch(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"old_pitch": 1.0, "new_pitch": 0.8}

    def _t_set_music_volume(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"status": "done", "action": args.get("action")}

    def _t_play_sound(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        return True, {"status": "done", "sound": args.get("sound") or args.get("name")}

    @staticmethod
    def _music_title(args: Dict[str, Any]) -> str:
        return str(args.get("title") or args.get("text") or args.get("query") or args.get("prompt")
                   or args.get("theme") or args.get("style") or "трек")

    def _t_request_music(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        title = self._music_title(args)
        return True, {"status": "done", "event": "started", "track_id": self._stand.player.request(title),
                      "title": title}

    def _t_generate_music(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """Генерация: заказ принят, трек ещё пишется (``pending`` как у SongOrder/InstrumentalOrder, #5092).

        Мост ожидания стенд кладёт в библиотеку и играет сразу — как живой мост, пока студия не закончила.
        «выполнен успешно» про такой заказ врал бы: исход скажет поток, когда закончит."""
        title = self._music_title(args)
        kind = str(args.get("kind") or "instrumental")
        track = self._stand.library.compose(title, kind=kind, genre=str(args.get("style") or ""))
        deck = self._stand.player.library(track["id"], title)
        pending = "song" if kind in ("song", "robot_song") else "instrumental"
        return True, {"status": "done", "ok": True, "pending": pending, "event": "started", "track_id": deck,
                      "library_id": track["id"], "title": title}

    def _t_edit_music(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """``EditMusicTool``: правка играющего - из слов человека (``heard_text`` хода), а без них - из слота ``change``. Чем
        играть дальше («дальше вживую», «следующий трек») стенд не ведёт - честный ``no_fake_owner``."""
        words, change = self._stand.heard, str(args.get("change") or "")
        in_set = self._stand.player.set_running
        if change == music_kn.NEXT_TRACK or next_route(words, in_set, False) or render_route(words, in_set):
            return False, {"status": "rejected", "reason": NO_FAKE, "tool": "edit_music", "change": change}
        kinds = track_edit.music_edits(words) or ((change,) if change in music_kn.TRACK_EDITS else ())
        done = self._stand.player.edit(kinds)
        return done["ok"], done

    def _t_search_web(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """``SearchWebTool`` над :data:`WEB`: ничего не нашлось - ноль строк, а не отказ (как у ``WebSearch._found``)."""
        query = str(args.get("query") or "")
        rows = next((rows for stem, rows in WEB.items() if stem in query.lower()), ())
        return True, {"query": query, "results": [dict(row) for row in rows], "backend": "stand"}

    def _t_dj_set(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """``DjSetTool``: ``stop`` - сет, а без сета - дека (``was_playing`` - была ли музыка, по нему фраза
        ``knowledge.DJ_DONE``); ``start`` - новый сет снимает идущий."""
        player, action = self._stand.player, str(args.get("action") or "start")
        if action == "stop":
            if not player.set_running:
                result = player.stop("user_stop")
                return True, {**result, "was_playing": result["track_id"] is not None}
            return True, {**player.close_set("user_stop"), "was_playing": True}
        if action != "start":
            return False, {"status": "rejected", "reason": f"action={action!r}: есть только start и stop"}
        theme = str(args.get("theme") or "")
        return True, {**player.start_set(theme), "theme": theme}

    def _t_music_library(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """``MusicLibraryTool`` над :class:`FakeLibrary`: list / search / info / play / delete; «эта песня»
        (``track_ref=last_generated``) - последняя сочинённая. Играет только ``play`` (у живого ``starts_music`` - флаг
        одного действия). Остальных правок библиотеки стенд не ведёт - честный ``no_fake_owner``."""
        library, action = self._stand.library, str(args.get("action") or "")
        named = str(args.get("track_id") or "")
        track_id = library.fresh() or named if args.get(REF_ARG) == LAST_GENERATED else named
        if action == "list":
            tracks = library.list_tracks(int(args.get("limit") or 20))
            return True, {"tracks": tracks, "total": library.count, "shown": len(tracks),
                          "sort_by": args.get("sort_by") or "recent"}
        if action == "search":
            query = str(args.get("query") or "")
            tracks = library.search_tracks(query, int(args.get("limit") or 5))
            return True, {"query": query, "tracks": tracks, "total": len(tracks)}
        if action in ("info", "play", "delete") and not track_id:
            return False, {"status": "rejected", "reason": f"для '{action}' нужен track_id (из list / search)"}
        if action == "info":
            info = library.info(track_id)
            return (True, info) if info else (False, {"status": "rejected", "reason": "unknown_track",
                                                      "track_id": track_id})
        if action == "play":
            track = library.get(track_id)
            if track is None:
                return False, {"status": "rejected", "reason": "track_not_found", "track_id": track_id}
            deck = self._stand.player.library(track_id, track["title"])
            return True, {"ok": True, "track_id": deck, "library_id": track_id, "title": track["title"],
                          "duration_s": track["duration_ms"] / 1000.0}
        if action == "delete":
            return self._delete_track(track_id, args.get("confirm") is True)
        return False, {"status": "rejected", "reason": NO_FAKE, "tool": "music_library", "action": action}

    def _delete_track(self, track_id: str, confirmed: bool) -> Tuple[bool, Dict[str, Any]]:
        """``MusicLibraryTool._delete``: сначала вопрос человеку (настоящий ``DeleteConfirmation``), удаляет только «да»."""
        track = self._stand.library.get(track_id)
        if track is None:
            return False, {"status": "rejected", "reason": "track_not_found", "track_id": track_id}
        named = {"track_id": track_id, "title": track["title"]}
        if not self._delete_question.settle(track_id, confirmed):
            return False, {"status": "rejected", "reason": "needs_confirmation", **named,
                           "message": library_delete_question_text(track["title"])}
        self._stand.library.delete(track_id)
        return True, {**named, "message": library_delete_text(track["title"])}

    def _t_stop_music(self, args: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        """``StopMusicTool``: с ``track_id`` - снять только его; иначе сет и дека через владельцев
        (``MCPServer._stop_deck``), а в тишине - явный стоп деки всё равно (строка ``track_id=None``, как у живого).
        ``was_playing`` - играло ли до стопа: по нему диалог выбирает фразу (``knowledge.TOOL_PHRASES``)."""
        player = self._stand.player
        track_id = str(args.get("track_id") or "")
        if track_id:
            if track_id != player.track_id:
                return True, {"was_playing": False, "stopped": False, "track_id": track_id}
            player.stop("user_stop")
            return True, {"was_playing": True, "stopped": True, "track_id": track_id}
        was_playing = player.playing or player.set_running
        player.close_set("user_stop")
        if player.playing:
            player.stop("user_stop")
        if not was_playing:
            player.stop("user_stop")
        return True, {"was_playing": was_playing}


#: Темп и форма трека на деке стенда: поля строки ``started`` (звука нет, значения - только форма строки).
STAND_BPM = 100.0
STAND_FORM_BEATS = 64.0


class FakePlayer:
    """Владелец плеера v2 (``engine/player_owner.py`` ``PlayerOwner`` и сет ``engine/session.py`` ``SetSession``):
    одна дека, что на ней и идёт ли сет. Строки - в форматах живого и в тех же случаях: ``started`` - трек встал на
    деку; ``stop`` - на КАЖДЫЙ стоп владельца, в тишине тоже (``track_id=None``, живой 26.10 20:57:50); стоп сета -
    строка сета, затем стоп деки. id треков - как у живого: сет ``setNNNNN:01:A``, заказ ``reqNNNNN:01:A``, трек
    библиотеки ``gen_<id8>_<время>``. Каждое изменение - снимок ``/voice/music/state`` в сессию и память музыки."""

    def __init__(self, stand: "DryStand") -> None:
        self._stand = stand
        self._track: Optional[str] = None
        self._title: Optional[str] = None
        self._dj: Dict[str, Any] = {"enabled": False}
        self._set_id: Optional[str] = None
        self._target = track_edit.EditTarget(track_edit.NONE)  # что играет - глазами правки
        self._n = 0

    @property
    def track_id(self) -> Optional[str]:
        return self._track

    @property
    def playing(self) -> bool:
        return self._track is not None

    @property
    def set_running(self) -> bool:
        return self._set_id is not None

    def busy(self) -> bool:
        """Играет трек или включён сет - как «busy» предусловия акта харнесса (``_e2e_music_stop_py``)."""
        return self.playing or bool(self._dj.get("enabled"))

    def deck(self) -> Dict[str, Any]:
        return {"playing": self.playing, "track_id": self._track, "title": self._title, "dj": dict(self._dj)}

    def _seq(self) -> int:
        self._n += 1
        return self._n

    def play(self, track_id: str, title: str, dj: Optional[Mapping[str, Any]] = None) -> str:
        """``PlayerOwner.play`` и его ``started``: трек на деке, строка старта, снимок."""
        self._track, self._title = track_id, title
        self._dj = {"title": title, **(dj or {}), "enabled": bool((dj or {}).get("enabled"))}
        kind = track_edit.FILE if self._dj.get("source") == "generated" else track_edit.SYNTH
        self._target = track_edit.EditTarget(kind, STAND_BPM, str(self._dj.get("style") or music_kn.DEFAULT_STYLE))
        # player_owner.py: f"🎵 [music] started track_id={track_id} " + поля старта ``k=v`` через пробел
        self._stand.emit(f"🎵 [music] started track_id={track_id} clock_beat=0.0 start_beat=0.0 phase_in_form=0 "
                         f"late_beats=0.0 bpm={STAND_BPM} deck=A form_beats={STAND_FORM_BEATS} players_aligned=True "
                         f"latency_s=0.0")
        self.publish()
        return track_id

    def start(self, title: str) -> str:
        """Трек на деке без сета (как заказ ``request_music``)."""
        return self.request(title)

    def request(self, title: str) -> str:
        """``RequestMusicTool``: идущий сет уступает деку (``give_way("request_music")``), заказ - на неё. Конца треков
        у стенда нет, поэтому сет, который у робота вернулся бы после заказа (``engine/set_break.py``), здесь стоит."""
        self.close_set("request_music")
        return self.play(f"req{self._seq():05d}:01:A", title, {"title": title, "source": "synth"})

    def library(self, library_id: str, title: str) -> str:
        """``engine/gen/library_play.py``: идущий сет уступает деку (``music_library``), трек кэша - на неё."""
        self.close_set("music_library")
        self._seq()
        return self.play(f"gen_{library_id[:8]}_{int(self._stand.clock.now())}", title,
                         {"title": title, "source": "generated", "library_id": library_id})

    def start_set(self, theme: str, style: str = "") -> Dict[str, Any]:
        """``DjSetTool._start``: идущий сет снимается (``new_set``), новый ставит свой первый трек."""
        self.close_set("new_set")
        set_id = f"set{self._seq():05d}"
        self._set_id = set_id
        track = self.play(f"{set_id}:01:A", f"сет «{theme}»" if theme else "диджей-сет",
                          {"enabled": True, "theme": theme, "source": "synth", **({"style": style} if style else {})})
        return {"ok": True, "track_id": track, "set_id": set_id}

    def edit(self, kinds: Sequence[str]) -> Dict[str, Any]:
        """``TrackEditor.edit``: решение и фраза исхода - настоящие (``rob_box_music.track_edit``), вместо звука - темп,
        тембр и бас деки. Настроение сета - новый сет в его стиле, остальное под сетом правится, как свой трек."""
        target, track = self._target, self._track
        if self.set_running and set(kinds) & set(music_kn.SET_VIBES):
            target = replace(target, kind=track_edit.SET)
        plan = track_edit.plan_edit(kinds, target)
        if plan.changes_sound:
            self._target = replace(target, bpm=plan.bpm, timbre=plan.timbre, bass_db=plan.bass_db, cut=plan.cut)
            # engine/track_edit.py: f"🎚️ [music] edit applied track_id={track_id} at_beat={…:g} " f"bpm={…:g}"
            self._stand.emit(f"🎚️ [music] edit applied track_id={track} at_beat={STAND_FORM_BEATS:g} bpm={plan.bpm:g}")
        elif plan.restyle:
            track = self.start_set(str(self._dj.get("theme") or ""), plan.restyle)["track_id"]
        # engine/track_edit.py: f"🎚️ [edit] слова {…} играет={target.kind} track_id={…} → сделано={…} предел={…} …"
        self._stand.emit(f"🎚️ [edit] слова {list(kinds)} играет={target.kind} track_id={track or '—'} → "
                         f"сделано={list(plan.applied)} предел={list(plan.limited)} дальше={list(plan.kept)} "
                         f"нет в треке={list(plan.missing)} отказ={plan.refused or '—'}")
        clean = not (plan.limited or plan.refused or plan.missing)
        return {"ok": bool(plan.applied or plan.limited or plan.kept), "track_id": track, "changes": list(plan.applied),
                "limited": list(plan.limited), "kept": list(plan.kept), "missing": list(plan.missing), "backing": False,
                "message": track_edit.edit_text(plan), "heard": bool(plan.applied) and clean,
                **({"bpm": int(plan.bpm)} if target.kind == track_edit.SYNTH else {}),
                **({"restyle": plan.restyle} if plan.restyle else {})}

    def close_set(self, reason: str) -> Optional[Dict[str, Any]]:
        """``DjSetTool.close_set`` → ``SetSession.stop``: строка сета, затем стоп деки. Сета нет - ничего."""
        if self._set_id is None:
            return None
        set_id, self._set_id = self._set_id, None
        # session.py: f"🎧 [set] {self.set_id} stop reason={reason}"
        self._stand.emit(f"🎧 [set] {set_id} stop reason={reason}")
        return {**self.stop(reason), "set_id": set_id}

    def stop(self, reason: str = "user_stop") -> Dict[str, Any]:
        """``PlayerOwner.stop``: дека пуста, строка ``stop`` всегда (в тишине - ``track_id=None``), снимок ``idle``."""
        last = self._track
        self._track = self._title = None
        self._dj = {"enabled": False}
        self._target = track_edit.EditTarget(track_edit.NONE)
        # player_owner.py: f"🎵 [music] stop track_id={last} reason={reason}"
        self._stand.emit(f"🎵 [music] stop track_id={last} reason={reason}")
        self.publish()
        return {"ok": True, "track_id": last}

    def publish(self) -> None:
        """Latched-снимок ``/voice/music/state`` (после старта, стопа и при запуске ноды)."""
        stand = self._stand
        payload = build_music_state_payload(playing=self.playing, track_id=self._track, dj=dict(self._dj),
                                            ts=stand.clock.now())
        snap = parse_music_state(payload)
        stand.music_mem.observe_state(snap, now=stand.clock.now())
        stand.session.set_music(MusicStateRef("playing" if self._track else "idle", track_id=self._track,
                                              title=self._title))


#: Что лежит в библиотеке сгенерированной музыки робота до прогона (``/data/music_library``): знание фейка о мире. Старые
#: первыми. Песен больше, чем показывает список (20), как у робота (31.12.2026 - 483): что найдёт поиск, в списке не видно.
#: При трёх песнях модель шесть раз из девяти отвечала на «найди про дождь» по списку, поиска не позвав, - и была права.
LIBRARY_SEED: Tuple[Mapping[str, Any], ...] = (
    {"title": "Дождь над мастерской", "kind": "instrumental", "genre": "ambient", "mood": "спокойное",
     "tags": ("дождь", "ночь")},
    {"title": "Ночная пайка", "kind": "instrumental", "genre": "lofi", "mood": "уютное", "tags": ("мастерская",)},
    *({"title": title, "kind": "instrumental", "genre": genre, "mood": mood} for genre, mood, titles in (
        ("lofi", "спокойное", ("Чай на подоконнике", "Медленный вечер", "Кот на клавишах", "Пыль на пластинке")),
        ("synthwave", "бодрое", ("Неон над трассой", "Последний трамвай", "Ночной эфир", "Красный закат")),
        ("rock", "злое", ("Искры из-под кабеля", "Гаражный шторм", "Ржавый болт")),
        ("chiptune", "весёлое", ("Восемь бит удачи", "Прыгай, пиксель", "Бонусный уровень")),
        ("jazz", "уютное", ("Джаз для паяльника", "Полночный саксофон", "Кофе без сахара")),
        ("orchestral", "торжественное", ("Марш мастеров", "Большой пуск")),
        ("breaks", "бодрое", ("Сборочный цех", "Бег по проводам", "Пятая передача"))) for title in titles),
)
#: Поля строки списка, как ``gen_library._brief`` (без текстов песен и служебных полей).
LIBRARY_BRIEF = ("id", "title", "kind", "genre", "mood", "tags", "rating", "play_count", "duration_ms", "created_at",
                 "last_played_at")


class FakeLibrary:
    """Владелец библиотеки сгенерированной музыки (``tools/gen_library.py``): список, поиск, подробности, удаление трека.
    Генерация кладёт трек сюда. ``info`` - только по id, который библиотека сама назвала в ответе list / search
    (``NamedTracks``, #4025); иначе ``unknown_track``. Последнюю сочинённую (:meth:`fresh`) называет код."""

    def __init__(self, clock: FakeClock) -> None:
        self._clock = clock
        self._tracks: List[Dict[str, Any]] = []
        self._named: Set[str] = set()
        self._fresh = ""
        for seed in LIBRARY_SEED:
            self.add(**seed)

    @property
    def count(self) -> int:
        return len(self._tracks)

    def add(self, title: str, kind: str = "instrumental", genre: str = "", mood: str = "",
            tags: Sequence[str] = ()) -> Dict[str, Any]:
        track = {"id": str(uuid.uuid4()), "title": title, "kind": kind, "genre": genre, "mood": mood,
                 "tags": list(tags), "rating": 0, "play_count": 0, "duration_ms": 150000,
                 "created_at": self._clock.now(), "last_played_at": None}
        self._tracks.insert(0, track)  # recent - свежие первыми
        return track

    def compose(self, title: str, kind: str, genre: str) -> Dict[str, Any]:
        """Трек, который робот сочинил в этом прогоне: на него укажет «эта песня» (``LastGenerated``, #4216)."""
        track = self.add(title, kind=kind, genre=genre)
        self._fresh = track["id"]
        self._named.add(self._fresh)
        return track

    def fresh(self) -> str:
        """id последнего сочинённого трека; не сочиняли или уже удалён - пусто."""
        return self._fresh

    def get(self, track_id: str) -> Optional[Dict[str, Any]]:
        return next((t for t in self._tracks if t["id"] == track_id), None)

    def delete(self, track_id: str) -> None:
        self._tracks = [t for t in self._tracks if t["id"] != track_id]
        self._fresh = "" if self._fresh == track_id else self._fresh

    def _named_brief(self, tracks: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
        self._named.update(t["id"] for t in tracks)
        return [{k: t.get(k) for k in LIBRARY_BRIEF} for t in tracks]

    def list_tracks(self, limit: int = 20) -> List[Dict[str, Any]]:
        return self._named_brief(self._tracks[:max(1, min(100, limit))])

    def search_tracks(self, query: str, limit: int = 5) -> List[Dict[str, Any]]:
        """Подстрока без регистра по названию, жанру, настроению, тегам (у живого - и по prompt / lyrics / notes)."""
        needle = query.strip().lower()
        found = [t for t in self._tracks if needle and needle in " ".join(
            [t["title"], t["genre"], t["mood"], *t["tags"]]).lower()]
        return self._named_brief(found[:max(1, min(20, limit))])

    def info(self, track_id: str) -> Optional[Dict[str, Any]]:
        track = self.get(track_id) if track_id in self._named else None
        return {**track, "success": True} if track else None


# ── Порты хода ────────────────────────────────────────────────────────────────────────────────────────────────────


class DryPorts(V2Ports):
    """``V2Ports`` без ROS: LLM-вызов и исполнитель — настоящие (родитель), речь/стадии/интент — фейковые владельцы."""

    def __init__(self, stand: "DryStand", llm: Any, counter: CallCounter, tools: FakeTools) -> None:
        super().__init__(None, llm, counter, tools, log=stand.emit, epoch=lambda: stand.session.snapshot.epoch)
        self._stand = stand
        self.stages: List[Tuple[str, str, str]] = []
        self.intents: List[str] = []

    def say(self, turn_id: str, epoch: int, text: str, voice: Optional[str] = None,
            emotion: Optional[str] = None) -> str:
        return self._stand.speech.say(turn_id, epoch, text, voice)

    def stage(self, turn_id: str, epoch: int, stage: str, status: str, reason: str = "", cls: Optional[str] = None,
              llm_calls: int = 0, provider: str = "", source: str = "") -> None:
        self.stages.append((stage, status, reason))

    def cancel_speech(self, epoch: int, reason: str, boundary: str = "as_requested") -> None:
        self._stand.speech.pending.clear()

    def stop_perform(self, how: str) -> bool:
        return False

    def perform(self, turn_id: str, epoch: int, perf: Any, edit: bool) -> Optional[Mapping[str, Any]]:
        """Владелец выступлений (на роботе - ``PerformHost``, ``dialog_v2_ports.V2Ports.perform``): сегменты звучат
        у него, ход пишет ``выступление старт kind=…`` по исходу ``pending`` - строку, по которой марафон судит
        «выступление взял владелец» (n412, n810). Без владельца ``V2Ports`` отдавал ``None``: сегменты звучали
        репликами хода, строки старта не было ни при каком ответе модели (n810 красный с #4268). Такты, подложку и
        паузы стенд не исполняет; сегменты «отзвучивают» сразу (:class:`FakeSpeech`), конец (``block_end`` → журнал
        ходов) - после хода (:meth:`DryStand.end_performances`). Строк ``[perform]``/``PlanEvent`` стенд не пишет:
        такие паттерны акустические (``dry_marathon._ACOUSTIC_PATTERN``)."""
        voices = perf.voice_per_segment or ("",) * len(perf.segments)
        for segment, voice in zip(perf.segments, voices):
            self._stand.speech.say(turn_id, epoch, segment, voice or None)
        self._stand.performed.append((turn_id, len(perf.segments)))
        return {"status": "pending"}

    def intent(self, turn_id: str, epoch: int, kind: str) -> None:
        self.intents.append(kind)


# ── Стенд ─────────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass
class HearResult:
    """Итог одной реплики на стенде: адресована ли, агрегат хода, что сказано, что вызвано."""

    text: str
    addressed: bool
    reason: str = ""
    source: str = ""
    aggregate: Any = None
    said: List[str] = field(default_factory=list)
    #: Голос каждой реплики ``said`` (``""`` - голос робота/рассказчика; иначе голос роли, его дал код).
    voices: List[str] = field(default_factory=list)
    tools: List[str] = field(default_factory=list)
    llm_calls: int = 0
    log: str = ""
    touched: Set[str] = field(default_factory=set)
    #: Исходы действий хода из e2e-БД: ``(тул, статус, причина)`` — «вызван» ещё не «исполнен» (``rejected{…}``).
    outcomes: List[Tuple[str, str, Optional[str]]] = field(default_factory=list)
    #: Вид Tier-1, которым ход закрыт кодом без LLM (``knowledge.TIER1_KINDS``); ``""`` - ход шёл к модели.
    tier1: str = ""
    #: Время хода по движку (реплика → итог, с ожиданием LLM и исполнителей), мс; у варианта C плюс ответ классификатора.
    latency_ms: int = 0
    #: Токены вызовов LLM хода (от провайдера, если прислал ``usage``; фейк - 0).
    tokens: int = 0
    #: Тулы, которые увидела модель (срез хода); ход без LLM - пусто. Тулы, добавленные мостом позже, - в ``widened``.
    offered: List[str] = field(default_factory=list)
    #: Тулы вне среза, которые мост добавил в запрос после ``tool_not_available`` (``tools_view.widen_for``, #3960).
    widened: List[str] = field(default_factory=list)
    #: Вариант понимания, на котором шёл ход (``understanding_variants``), и выбор классификатора (вариант C).
    variant: str = uv.A
    route: Any = None
    #: Вызовы тулов хода с аргументами (``tools`` - только имена) и ответ человека «да» на вопрос тула (подтверждение).
    calls: List[Tuple[str, Dict[str, Any]]] = field(default_factory=list)
    asked_yes: bool = False


_TIER1_LINE = re.compile(re.escape(LOG_MARK) + r" tier1 kind=(\w+)")
_ASKED_YES_LINE = re.compile(re.escape(LOG_MARK) + " " + re.escape(ASK_MARK) + " ответ да")
_WIDENED_LINE = re.compile(r"tool_not_available → в запрос добавлены тулы \[(.*?)\]")


def tier1_kind(log: str) -> str:
    """Вид Tier-1 хода по строке движка ``🧭 [turn-v2] tier1 kind=…`` (та же строка, что читает живой харнесс)."""
    found = _TIER1_LINE.search(log)
    return found.group(1) if found else ""


def widened_tools(log: str) -> List[str]:
    """Тулы, которые мост добавил в запрос ``tool_not_available → …`` (строки моста команд в логе хода)."""
    return [name.strip(" '\"") for line in _WIDENED_LINE.findall(log) for name in line.split(",") if name.strip(" '\"")]


class DryStand:
    """Один «робот» без железа: сессия, бэклог, память, движок хода. ``llm`` — уже собранная цепочка с мостом команд
    (``assemble_llm``) или фейковый провайдер в обёртке моста; ``counter`` считает её настоящие вызовы.

    ``variant`` - кто понимает фразу (``understanding_variants``: ``A`` как на роботе, ``B`` модель, ``C`` классификатор
    ``router``); подмена Tier-1 и среза тулов живёт только на время реплики. ``memory_path`` - файл e2e-памяти, который
    переживает прогон (консоль ``--db``); вне боевой ``/data``. ``clock`` - часы: по умолчанию ночь мастерской
    (:class:`FakeClock`, марафон), у консоли - настоящее время (:class:`LiveClock`)."""

    def __init__(self, llm: Any, counter: CallCounter, system_prompt: str, workdir: Path,
                 wake: Optional[Sequence[str]] = None, *, variant: str = uv.A, router: Any = None,
                 memory_path: Optional[Path] = None, clock: Optional[FakeClock] = None) -> None:
        self.workdir = Path(workdir)
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.variant = uv.check(variant)
        if self.variant == uv.C and router is None:
            raise ValueError("вариант C без классификатора (router): нечем выбирать группу тулов")
        self.router = router
        if memory_path is not None and inside_robot_data(str(memory_path)):
            raise ValueError(f"память {memory_path} внутри боевой /data: она общая с живыми людьми, e2e-память - вне неё")
        self._memory_path = Path(memory_path) if memory_path is not None else None
        self.clock = clock or FakeClock()
        self.counter = counter
        self.llm = llm
        self.system_prompt = system_prompt
        self.wake = list(wake) if wake is not None else robot_wake()
        self.speakers = FakeSpeakers()
        self.phrase_voices: Dict[str, Mapping[str, Any]] = {}  # биометрия фразы по её id (реестр хоста, #4141)
        self.voice_provider = ROBOT_DEFAULT_PROVIDER
        self.current_voice_id = ""
        self.heard = ""  # реплика идущего хода: скрытый аргумент ``heard_text`` (``llm_adapter.TURN_CONTEXT_ARGS``)
        self.touched: Set[str] = set()
        self._log = StepLog()
        self._utterances = 0
        self._memory_gen = 0
        self.memory = self._new_memory()
        self.speaker_memory = self._new_speaker_memory()
        self._turn_memory: Tuple[Optional[str], Optional[Mapping[str, Any]]] = (None, None)
        self.ros_node = _FakeRosNode(self.emit, self.memory)
        self.speech = FakeSpeech(self.emit)
        #: Выступления хода, взятые фейковым владельцем (:meth:`DryPorts.perform`): ``(turn_id, сегментов)``.
        self.performed: List[Tuple[str, int]] = []
        self.session = Session(kn.AGENTS[0], clock=self.clock.now, wake_words=self.wake, owners=robot_owners())
        self.backlog = Backlog()
        self.music_mem = MusicStateMemory()
        self.library = FakeLibrary(self.clock)
        self.player = FakePlayer(self)
        self.player.publish()  # плеер при старте публикует latched-снимок «idle»: раздел music_state не «unknown»
        self.tools = FakeTools(self)
        self.ports = DryPorts(self, llm, counter, self.tools)
        self.events = open_events(str(self.workdir / "e2e_dialog.db"), "dry-marathon")
        #: Неясное «спой» решают очки кода (``DeterministicChooser``), а не вопрос модели; библиотек пьес у стенда нет.
        sing = load_sing_host().SingRouteHost(DeterministicChooser(), lambda: (), self.emit)
        self.engine = TurnEngine(self.session, self.ports, system_prompt=system_prompt, sections=self._sections,
                                 clock=self.clock.now, events=self.events, log=_EngineLog(self.emit), sing=sing,
                                 phrase_voice=self._phrase_voice)

    # -- служебное ------------------------------------------------------------------------------------------------

    def emit(self, line: str) -> None:
        self._log.add(line)

    def touch(self, owner: str) -> None:
        self.touched.add(owner)

    def _sections(self, snap: Any, _text: str) -> Mapping[str, Any]:
        """Разделы снимка, как ``dialog_node._sections``: собеседник, музыка и ``speaker_memory`` хода (#3919)."""
        return host_sections(snap, self.music_mem, (), self._turn_memory)

    async def _note_speaker(self, decision: Addressed) -> None:
        """Начало хода, как ``dialog_node._note_speaker`` (#3919): подтверждённому собеседнику - его профиль и факты
        из e2e-памяти в раздел ``speaker_memory`` снимка (настоящий ``SpeakerMemory``, строка ``🧠 [speaker-memory]``)."""
        speaker = self.session.snapshot.speaker
        counts = decision.source != BARE_WAKE and bool(decision.text.strip())  # пустой ход - не диалог (как у v1)
        section = await self.speaker_memory.section(speaker) if counts else None
        self._turn_memory = (profiled_person(speaker), section)

    def _new_speaker_memory(self) -> SpeakerMemory:
        """Память собеседника хоста в режиме e2e: профиль - в памяти процесса, факты - из e2e-памяти стенда."""
        return SpeakerMemory("", "", e2e_facts_db=str(self.memory.db_path), is_e2e=lambda: True,
                             log=_EngineLog(self.emit))

    async def _phrase_voice(self, uid: str, _wait_s: float) -> Optional[Mapping[str, Any]]:
        """Голос фразы по её id, как ``UtteranceSpeakerRegistry.resolve`` хоста: фейковая биометрия здесь приходит до
        STT, ждать нечего."""
        return self.phrase_voices.get(uid)

    def _new_memory(self) -> VoiceMemory:
        self._memory_gen += 1
        path = self.workdir / f"voice_memory_{self._memory_gen}.e2e.db"
        if self._memory_path is not None and self._memory_gen == 1:  # консоль ``--db``: память переживает запуск
            self._memory_path.parent.mkdir(parents=True, exist_ok=True)
            path = self._memory_path
        # Ollama в сухом прогоне нет: векторный поиск выключен (FTS5 работает), порт закрыт — отказ мгновенный
        return VoiceMemory(str(path), ollama_base_url="http://127.0.0.1:9", ollama_timeout=0.2)

    def reset_memory(self) -> None:
        """Чистая e2e-память фактов (``enter_e2e_mode`` харнесса стирает e2e-БД, #2781, #2890); профили собеседников
        хоста в e2e - тоже заново (``dialog_node._apply_e2e_mode`` → ``SpeakerMemory.reset_e2e``)."""
        self.memory.close()
        self.memory = self._new_memory()
        self.ros_node.voice_memory = self.memory
        self.speaker_memory = self._new_speaker_memory()

    def reset_speakers(self) -> None:
        """Чистая e2e-БД дикторов: каст стёрт (``enter_e2e_mode`` харнесса, #2750)."""
        self.speakers = FakeSpeakers()

    def stop_music_for_act(self) -> str:
        """Предусловие акта харнесса (``ensure_music_stopped_for_act``, #3871/#4027): играет трек или сет - стоп теми
        же тулами, что у харнесса (``dj_set stop``, затем ``stop_music``). Строки стопа - в лог харнесса, не шага.
        Вердикт - как у харнесса: ``was_idle`` | ``stopped``."""
        self._log = StepLog()
        if not self.player.busy():
            return "was_idle"
        self.tools._t_dj_set({"action": "stop"})  # noqa: SLF001 - вызов тула мимо хода, как /mcp/execute харнесса
        self.tools._t_stop_music({})  # noqa: SLF001
        return "stopped"

    def reset_session(self) -> None:
        """``/dialog/control reset`` перед актом (``reset_dialog_v2_session_for_act``): эпоха + 1, окно ходов пусто,
        автоматическая память собеседника снова видна — как ``apply_control`` ядра: прошлую эпоху её могла скрыть
        Tier-1 «новая сессия» (#4694 n1009), служебный сброс перед актом режим не наследует."""
        self.session.reset(speaker_memory_visible=True)
        self.engine.log.reset()

    def close(self) -> None:
        if self.events is not None:
            self.events.close()
        self.memory.close()

    # -- вход -----------------------------------------------------------------------------------------------------

    def _utterance_msg(self, text: str, started: float, ended: float, uid: str, source: str = "respeaker") -> Any:
        def stamp(t: float) -> Any:
            return types.SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9))

        return types.SimpleNamespace(text=text, source=source, started_at=stamp(started), ended_at=stamp(ended),
                                     utterance_id=uid, chat_id=0)

    async def hear(self, text: str, voice_id: str = "", *, gap_s: float = STEP_GAP_S,
                   source: str = "respeaker") -> HearResult:
        """Реплика человека голосом ``voice_id``: STT → биометрия → адресация → (ход | бэклог). Как ``_on_utterance``
        и ``_on_speaker`` хоста ``dialog_node``, только с фейковой биометрией и моделью времени. ``source`` - откуда
        реплика (``address.SOURCE_*``): ``operator`` адресован без вейка - так говорит консоль ``scripts/dialogue``."""
        self._log = StepLog()
        self.touched = set()
        calls_before = self.counter.calls
        self.clock.advance(gap_s)
        started = self.clock.now()
        ended = self.clock.advance(len(text) / SPEECH_CPS)
        self._utterances += 1
        uid = f"dry-u{self._utterances}"
        self.current_voice_id, self.heard = voice_id, text
        msg = self._utterance_msg(text, started, ended, uid, source)
        self.emit(f"🎤 STT: {log_label(msg)}")
        bio = self.speakers.result_for(voice_id) if voice_id else {"is_known": False}
        if bio.get("is_known") and bio.get("name"):
            self.touch("speaker")
            # speaker_id_node.py: f"👤 Speaker: '{match.name}' confidence={…:.3f} ({elapsed:.0f} ms)"
            self.emit(f"👤 Speaker: '{bio['name']}' confidence={bio['confidence']:.3f} (400 ms)")
        elif bio.get("is_known"):
            self.touch("speaker")
            # speaker_id_node.py (#3858): f"👤 Speaker: безымянный профиль id={….speaker_id[:8]} (кличка …) (… ms)"
            new = "новый, " if bio.get("source") == SOURCE_ENROLL else ""
            self.emit(f"👤 Speaker: безымянный профиль id={bio['speaker_id'][:8]} ({new}кличка "
                      f"{FAKE_EPITHET!r}) (400 ms)")
        else:
            self.emit("👤 Speaker: unknown (400 ms)")  # speaker_id_node.py: f"👤 Speaker: unknown ({elapsed:.0f} ms)"
        person = str(bio.get("speaker_id") or "") if bio.get("is_known") else ""
        heard = heard_from(msg, now=ended, person_ref=person)
        self.phrase_voices[uid] = {**bio, "utterance_id": uid}
        self.session.set_speaker(speaker_ref(bio, now=ended, prev=self.session.snapshot.speaker))
        decision = decide_in_session(heard, self.backlog, self.wake, self.session.snapshot)
        if isinstance(decision, NotAddressed):
            return self._not_addressed(heard, decision, uid, bio)
        return await self._turn(decision, text, calls_before)

    def _not_addressed(self, heard: Any, decision: NotAddressed, uid: str, bio: Mapping[str, Any]) -> HearResult:
        self.backlog.add(heard)
        self.backlog.note_voice(uid, voice_tag(bio))
        # dialog_node.py: f"[backlog] accumulated reason={decision.reason} entries={…}"
        self.emit(f"[backlog] accumulated reason={decision.reason} entries="
                  f"{self.backlog.background_phrases(self.clock.now())}")
        self.clock.advance(BACKLOG_GAP_S)
        return HearResult(heard.text, False, decision.reason, log=self._log.text, touched=set(self.touched))

    async def _route(self, decision: Addressed) -> Any:
        """Выбор группы тулов классификатором до хода (вариант C); у других вариантов выбора нет. Ход, который закроет
        Tier-1 безопасности (стоп, тишина - код решает первым, до модели), Jev не зовёт."""
        if self.variant != uv.C:
            return None
        snap, safety = self.session.snapshot, uv.safety_match()
        for said in (decision.text, decision.command):
            command = safety(said, snap) if said else None
            if command is not None and not command.disputed:
                return None
        return await self.router.choose(decision.text, snap.music_playing)

    async def _turn(self, decision: Addressed, text: str, calls_before: int) -> HearResult:
        self.tools.calls.clear()
        self.speech.all.clear()
        route = await self._route(decision)
        offered: List[Tuple[str, ...]] = []
        await self._note_speaker(decision)
        with uv.installed(self.variant, offered, lambda: route.as_pair() if route is not None else None):
            agg = await self.engine.run(decision)
            await settle(self.engine)  # вереница (ADR-0165) идёт после закрытия хода: шаг стенда ждёт её итог
        spoken_s = self.speech.settle(self.engine, kn.AGENTS[0])
        self.clock.advance(spoken_s)
        self.end_performances()
        log = self._log.text
        return HearResult(text, True, source=decision.source, aggregate=agg,
                          said=[s.text for s in self.speech.all], voices=[s.voice for s in self.speech.all],
                          tools=[name for name, _ in self.tools.calls],
                          llm_calls=self.counter.calls - calls_before, log=log,
                          touched=set(self.touched), outcomes=self._outcomes(agg.turn_id), tier1=tier1_kind(log),
                          latency_ms=agg.latency_ms + int(getattr(route, "latency_ms", 0) or 0), tokens=agg.tokens,
                          offered=list(offered[0]) if offered else [], widened=widened_tools(log),
                          variant=self.variant, route=route, calls=[(n, dict(a)) for n, a in self.tools.calls],
                          asked_yes=_ASKED_YES_LINE.search(log) is not None)

    def end_performances(self) -> None:
        """Сегменты отзвучали - конец выступления в журнал ходов, как ``plan_host.note_perform_end`` по ``block_end``
        владельца (``done``): просьба в окне LLM закрыта исходом, а не висит «идёт» на следующих шагах."""
        for turn_id, segments in self.performed:
            self.engine.log.performance_ended(turn_id, "done", segments)
        self.performed.clear()

    def _outcomes(self, turn_id: str) -> List[Tuple[str, str, Optional[str]]]:
        """Исходы действий хода — читателем e2e-БД, которым пользуются ``turn_metrics`` и ``honesty_audit``."""
        if self.events is None:
            return []
        turn = next((t for t in reversed(e2e_db.load(Path(self.events.path))) if t.turn_id == turn_id), None)
        return [(a.get("tool", ""), a.get("status", ""), a.get("reason")) for a in (turn.actions if turn else [])]


def new_workdir(prefix: str = "dry_marathon_") -> Path:
    """Временный каталог e2e-БД: вне боевой ``/data`` (``open_events`` откажет иначе)."""
    return Path(tempfile.mkdtemp(prefix=prefix))


__all__ = ["DryPorts", "DryStand", "FakeClock", "LiveClock", "FakeLibrary", "FakePlayer", "FakeSpeakers", "FakeSpeech",
           "FakeTools", "HearResult", "NO_FAKE",
           "StepLog", "TOOL_OWNERS", "ensure_paths", "load_memory_tools", "load_tool_module", "new_workdir",
           "tier1_kind",
           "widened_tools"]
