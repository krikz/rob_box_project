"""Unit tests for MCP server startup behavior."""

import importlib.util
import os
import sys
import types
from pathlib import Path

import pytest


class _FakePublisher:
    """Captures every ``.publish(msg)`` call — no real rclpy publisher."""

    def __init__(self):
        self.published: list = []

    def publish(self, msg) -> None:
        self.published.append(msg.data)


class _FakeRegistry:
    def __init__(self):
        self.tools = []

    def register(self, tool):
        self.tools.append(tool.name)


class _FakeLogger:
    def __init__(self):
        self.info_messages = []
        self.error_messages = []
        self.warning_messages = []
        self.debug_messages = []

    def info(self, message):
        self.info_messages.append(message)

    def error(self, message):
        self.error_messages.append(message)

    def warning(self, message):
        self.warning_messages.append(message)

    def debug(self, message):
        self.debug_messages.append(message)


class _FakeParameter:
    def __init__(self, value):
        self.value = value


class _FakeServer:
    def __init__(self):
        self.registry = _FakeRegistry()
        self.waypoint_store = object()
        self.mapping_state = object()
        self.map_pose_source = object()
        self.map_layer_source = object()
        self._logger = _FakeLogger()

    def get_parameter(self, name):
        # ``_register_music_tools`` reads music_master_gain (music_max_amp went away
        # with the old LLM-code path, #3614).
        assert name == "music_master_gain"  # music_max_amp удалён в #3614 (потолок слоя кода LLM)
        return _FakeParameter(0.7)

    def get_logger(self):
        return self._logger

    def create_publisher(self, *_args, **_kwargs):
        """Снимок с камеры уходит в чат сам (``_chat_post``); куда именно - дело его теста."""
        return object()

    def create_subscription(self, *_args, **_kwargs):
        """Ухо робота слушают два тула одной подпиской (``ear_feed``)."""
        return object()

    def _register_gen_library_tools(self):
        self.gen_library_registered = True

    def _arm_form_end_timer(self, remaining_s):
        # Issue #3133 — записываем, на что взводился бы таймер конца формы.
        self.__dict__.setdefault("armed_form_end", []).append(remaining_s)


def _make_tool_class(tool_name):
    class _Tool:
        def __init__(self, *args, **kwargs):
            self.name = tool_name

    return _Tool


def _install_fake_mcp_server_dependencies(monkeypatch):
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_callback_groups = types.ModuleType("rclpy.callback_groups")
    rclpy_qos = types.ModuleType("rclpy.qos")
    # Issue #2781 — mcp_server.py gained ``from rcl_interfaces.msg import
    # SetParametersResult`` for the voice_memory e2e_mode parameters
    # callback (same pattern speaker_id_node already uses for its own
    # e2e_mode). Real ``rcl_interfaces`` needs a live ROS2 install, so it
    # gets the same module-stub treatment as ``rclpy``/``std_msgs`` here.
    rcl_interfaces = types.ModuleType("rcl_interfaces")
    rcl_interfaces_msg = types.ModuleType("rcl_interfaces.msg")
    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    registry_module = types.ModuleType("rob_box_mcp_tools.registry")
    tools_module = types.ModuleType("rob_box_mcp_tools.tools")
    waypoint_store_module = types.ModuleType("rob_box_mcp_tools.waypoint_store")
    mapping_state_module = types.ModuleType("rob_box_mcp_tools.mapping_state")

    class Node:
        pass

    class SetParametersResult:
        def __init__(self, successful: bool = True, reason: str = ""):
            self.successful = successful
            self.reason = reason

    class ReentrantCallbackGroup:
        pass

    class QoSProfile:
        def __init__(self, *args, **kwargs):
            pass

    class ReliabilityPolicy:
        RELIABLE = 1

    class HistoryPolicy:
        KEEP_LAST = 1

    class DurabilityPolicy:
        # Latched-топики mcp_server.py (снимок музыки) берут отсюда
        # TRANSIENT_LOCAL; без него модуль не импортируется (#1812).
        TRANSIENT_LOCAL = 1

    class String:
        def __init__(self):
            self.data = ""

    class MCPToolRegistry:
        pass

    class WaypointStore:
        pass

    class MappingState:
        pass

    tool_names = {
        "NavigateToWaypointTool": "navigate_to_waypoint",
        "NavigateToCoordinatesTool": "navigate_to_coordinates",
        "MoveDirectionTool": "move_direction",
        "StopNavigationTool": "stop_navigation",
        "ListWaypointsTool": "list_waypoints",
        "SaveWaypointTool": "save_waypoint",
        "DeleteWaypointTool": "delete_waypoint",
        "ClearWaypointsTool": "clear_waypoints",
        "GetCurrentPoseTool": "get_current_pose",
        "SetVolumeTool": "set_volume",
        "SetPitchTool": "set_pitch",
        "SetSpeedTool": "set_speed",
        "GetRobotStatusTool": "get_robot_status",
        "GetCurrentTimeTool": "get_current_time",
        "GetPerceptionContextTool": "get_perception_context",
        "GetBatteryLevelTool": "get_battery_level",
        "StartMappingTool": "start_mapping",
        "ContinueMappingTool": "continue_mapping",
        "FinishMappingTool": "finish_mapping",
        "OptimizeMapTool": "optimize_map",
        "LoadMapTool": "load_map",
        "PlayAnimationTool": "play_animation",
        "PlaySoundTool": "play_sound",
        "GetSoundInfoTool": "get_sound_info",
        "SpeakTextTool": "speak_text",
        "ListenForResponseTool": "listen_for_response",
        "EstimateTtsDurationTool": "estimate_tts_duration",
        "RegisterSpeakerTool": "register_speaker",
        "SetVoiceTool": "set_voice",
        "MemorySaveTool": "memory_save",
        "MemoryForgetTool": "memory_forget",
        "MemorySearchTool": "memory_search",
        "MemoryContextTool": "memory_context",
        "StopMusicTool": "stop_music",
        "LookupMelodyTool": "lookup_melody",
        "GetMusicStateTool": "get_music_state",
        "SetMusicVolumeTool": "set_music_volume",
        "FaqSearchTool": "faq_search",
        "SearchWebTool": "search_web",
    }

    for class_name, tool_name in tool_names.items():
        setattr(tools_module, class_name, _make_tool_class(tool_name))

    def _tools_module_fallback(name):
        """Issue #1812: ``mcp_server.py`` has grown far more tool imports
        (compose_music, generate_music, set_tts_provider, ...)
        than this fixture's hand-curated ``tool_names`` map tracks, so the
        whole module failed to import — one missing name at a time — every
        time a new tool was added upstream. PEP 562 module ``__getattr__``:
        anything not explicitly listed above gets a generic stub instead of
        an ``ImportError``; only tests that actually care about a tool's
        identity/behaviour need to list it in ``tool_names``.

        Must raise ``AttributeError`` (not synthesize a stub) for dunder
        names like ``__path__``/``__all__`` — the import machinery probes
        those to decide whether this is a package, and handing back a
        class instead of ``None``/a list breaks it with a confusing
        ``TypeError: 'type' object is not iterable``.
        """
        if name.startswith("__") and name.endswith("__"):
            raise AttributeError(name)
        return _make_tool_class(name)

    tools_module.__getattr__ = _tools_module_fallback

    rclpy_node.Node = Node
    rclpy_callback_groups.ReentrantCallbackGroup = ReentrantCallbackGroup
    rclpy_qos.QoSProfile = QoSProfile
    rclpy_qos.ReliabilityPolicy = ReliabilityPolicy
    rclpy_qos.HistoryPolicy = HistoryPolicy
    rclpy_qos.DurabilityPolicy = DurabilityPolicy
    rcl_interfaces_msg.SetParametersResult = SetParametersResult
    std_msgs_msg.String = String
    std_msgs_msg.UInt8MultiArray = type("UInt8MultiArray", (), {})  # уровни музыки (#3780)
    registry_module.MCPToolRegistry = MCPToolRegistry
    waypoint_store_module.WaypointStore = WaypointStore
    mapping_state_module.MappingState = MappingState

    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.node", rclpy_node)
    monkeypatch.setitem(sys.modules, "rclpy.callback_groups", rclpy_callback_groups)
    monkeypatch.setitem(sys.modules, "rclpy.qos", rclpy_qos)
    monkeypatch.setitem(sys.modules, "rcl_interfaces", rcl_interfaces)
    monkeypatch.setitem(sys.modules, "rcl_interfaces.msg", rcl_interfaces_msg)
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.registry", registry_module)
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_module)
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.waypoint_store", waypoint_store_module)
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.mapping_state", mapping_state_module)


def _load_mcp_server_module(monkeypatch):
    _install_fake_mcp_server_dependencies(monkeypatch)
    module_path = Path(__file__).resolve().parents[1] / "rob_box_mcp_tools" / "mcp_server.py"
    spec = importlib.util.spec_from_file_location("rob_box_mcp_tools.mcp_server", module_path)
    module = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class _FakeRuntime:
    """``RenardoRuntime`` без Renardo: запоминает стартовый уровень, логгер и то, как его поднимали."""

    def __init__(self, master_gain=None, boot=True, **_kw):
        self.gain = master_gain
        self.master_gain = master_gain
        self.logger = None
        self.boot_in_constructor = boot
        self.background_boots = 0
        self.logger_at_boot = None

    def attach_logger(self, logger):
        self.logger = logger

    def boot_in_background(self):
        self.background_boots += 1
        self.logger_at_boot = self.logger


@pytest.mark.unit
def test_deeds_for_later_live_in_a_file_and_the_clock_of_the_node_checks_them(monkeypatch):
    """ADR-0182: без таймера узла «напомни через час» осталось бы обещанием, без файла - до первого перезапуска."""
    module, paths, timers = _load_mcp_server_module(monkeypatch), [], []

    class _Later:
        name, tick_s = "later", 1.0

        def __init__(self, _node, path, charging, playing, hears):
            paths.append(path)
            self.charging, self.playing, self.hears = charging, playing, hears

        def tick(self):
            """Чей срок подошёл."""

        def listen(self):
            """Кто пришёл: без подписки «когда придёт Маша…» ждало бы вечно."""
            self.listens = True

    module.LaterTool = _Later
    ears = []
    node = types.SimpleNamespace(
        count_publishers=ears.count,
        registry=_FakeRegistry(),
        get_parameter=lambda name: _FakeParameter({"later_file": "/data/later.json"}[name]),
        create_timer=lambda period, tick: timers.append((period, tick)),
        battery_tool=types.SimpleNamespace(volts=None),
    )
    later = module._attach_later(node)
    assert (node.registry.tools, paths, timers) == (["later"], ["/data/later.json"], [(1.0, later.tick)]) and later.listens
    told = []
    for node.battery_tool.volts in (None, 38.4, 41.1):
        told.append(later.charging())
    assert told == [None, False, True], "батарея ещё молчит - не «провод отключили»"
    assert later.playing() is None, "деки ещё нет"
    node._player_owner = types.SimpleNamespace(is_playing=lambda: True)
    assert later.playing() is True
    assert later.hears() is False, "ухо выключено: темы звуков нет - «когда залает собака» обещать нельзя"
    ears.append("/audio/heard")
    assert later.hears() is True


@pytest.mark.unit
def test_register_tools_registers_music_tools_without_track_library(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)
    server = _FakeServer()
    server._register_music_tools = lambda: module.MCPServer._register_music_tools(server)

    module.RenardoRuntime = _FakeRuntime  # без Renardo/scsynth: подъём звукового сервера — свой тест

    class _FakeRtttl:
        def total(self):
            return 3

    module.RtttlLibrary = _FakeRtttl

    module.MCPServer._register_tools(server)

    assert "start_mapping" in server.registry.tools
    assert {"stop_music", "get_music_state", "set_music_volume"} <= set(server.registry.tools)
    assert "execute_music_code" not in server.registry.tools  # #3614: старый путь удалён
    assert server._renardo_runtime.gain == 0.7 and server._renardo_runtime.logger is server.get_logger()
    # #5636: Renardo поднимается в фоне (31 с на роботе), регистрация тулов и каталог его не ждут; логгер подключён
    # до подъёма - строки подъёма идут в журнал ноды
    runtime = server._renardo_runtime
    assert runtime.boot_in_constructor is False and runtime.background_boots == 1
    assert runtime.logger_at_boot is server.get_logger()
    assert not hasattr(module, "TrackLibrary")  # #3614: SQLite-медиатека треков с готовым Renardo-кодом удалена
    assert "lookup_melody" in server.registry.tools  # ноты — только из RTTTL-архива
    assert server.gen_library_registered  # раньше падение TrackLibrary обрывало регистрацию до gen_*


@pytest.mark.unit
@pytest.mark.parametrize("cpus", [1, 2, 4])
def test_recommended_executor_threads_never_returns_less_than_the_floor(monkeypatch, cpus):
    """#5891: на Sound Pi (4 ядра) было 4 потока - три ``show_metrics`` разом прождали срок 8 с."""
    module = _load_mcp_server_module(monkeypatch)

    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: set(range(cpus)), raising=False)

    assert module._recommended_executor_threads() == module.MIN_EXECUTOR_THREADS == 12


@pytest.mark.unit
def test_recommended_executor_threads_is_two_per_cpu_on_bigger_hosts(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)

    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: set(range(8)), raising=False)

    assert module._recommended_executor_threads() == 16


@pytest.mark.unit
def test_recommended_executor_threads_falls_back_to_cpu_count(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)

    def no_affinity(pid):
        raise OSError("no affinity on this platform")

    monkeypatch.setattr(os, "sched_getaffinity", no_affinity, raising=False)
    monkeypatch.setattr(os, "cpu_count", lambda: 10)

    assert module._recommended_executor_threads() == 20


# ---------------------------------------------------------------------------
# Issue #5631 — подписка, снятая на ходу, не роняет сервер тулов
# ---------------------------------------------------------------------------


class _InvalidHandle(RuntimeError):
    """Как ``rclpy.exceptions.InvalidHandle`` в Humble: наследник ``RuntimeError`` из pybind-модуля."""


class _SpinningExecutor:
    """``spin()`` бросает заготовленное по очереди, потом возвращается — как при остановке контекста."""

    def __init__(self, raised):
        self.raised = list(raised)
        self.spins = 0

    def spin(self):
        self.spins += 1
        if self.raised:
            raise self.raised.pop(0)


def _ticking_clock(step_s):
    """Часы, которые уходят вперёд на ``step_s`` с каждым вызовом."""
    state = {"now": 0.0}

    def clock():
        state["now"] += step_s
        return state["now"]

    return clock


@pytest.mark.unit
def test_spin_survives_a_subscription_destroyed_under_the_executor(monkeypatch):
    """Стенд HIL 13.12.2026: ``InvalidHandle`` из ``_take_subscription`` после ``save_waypoint`` — сервер крутится дальше."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    message = "cannot use Destroyable because destruction was requested"
    executor = _SpinningExecutor([_InvalidHandle(message), _InvalidHandle(message)])

    survived = module._spin_through_destroyed_entities(
        executor, logger, lambda: True, _InvalidHandle, _ticking_clock(60.0)
    )

    assert survived == 2
    assert executor.spins == 3  # два оборота с исключением и третий, который вернулся сам
    assert len(logger.warning_messages) == 2 and all("#5631" in text for text in logger.warning_messages)
    assert message in logger.warning_messages[0]
    assert logger.error_messages == []


class _RCLError(RuntimeError):
    """Как ``rclpy._rclpy_pybind11.RCLError`` в Humble."""


@pytest.mark.unit
def test_spin_survives_an_action_client_destroyed_under_the_executor(monkeypatch):
    """Стенд HIL 19.12.2026 02:28Z: клиент действия планировщика снят из потока тула, исполнитель бросил ``RCLError``
    «action client pointer is invalid» из ``take_status`` — сервер крутится дальше, как при снятой подписке."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    message = "Failed to take status with an action client: action client pointer is invalid, at action_client.c:470"
    executor = _SpinningExecutor([_RCLError(message)])

    survived = module._spin_through_destroyed_entities(
        executor,
        logger,
        lambda: True,
        (_InvalidHandle, _RCLError),
        _ticking_clock(60.0),
        survivable=lambda exc: isinstance(exc, _InvalidHandle) or module._destroyed_entity(exc),
    )

    assert survived == 1 and executor.spins == 2
    assert "#5631" in logger.warning_messages[0] and "pointer is invalid" in logger.warning_messages[0]


@pytest.mark.unit
def test_spin_does_not_survive_other_rcl_errors(monkeypatch):
    """``RCLError`` не о снятой сущности - не гонка: исполнитель не переживает его."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    executor = _SpinningExecutor([_RCLError("Failed to get number of ready entities for action client: wait set is invalid")])

    with pytest.raises(_RCLError):
        module._spin_through_destroyed_entities(
            executor,
            logger,
            lambda: True,
            (_InvalidHandle, _RCLError),
            _ticking_clock(1.0),
            survivable=lambda exc: isinstance(exc, _InvalidHandle) or module._destroyed_entity(exc),
        )

    assert executor.spins == 1 and logger.warning_messages == []


@pytest.mark.unit
def test_spin_does_not_swallow_other_errors(monkeypatch):
    """Ловится только снятая сущность: любая другая ошибка исполнителя роняет сервер, как раньше."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    executor = _SpinningExecutor([RuntimeError("другая беда")])

    with pytest.raises(RuntimeError, match="другая беда"):
        module._spin_through_destroyed_entities(executor, logger, lambda: True, _InvalidHandle, _ticking_clock(1.0))

    assert executor.spins == 1 and logger.warning_messages == []


@pytest.mark.unit
def test_spin_stops_when_the_context_is_down(monkeypatch):
    """Контекст остановлен, пока исполнитель бросал исключение, — новый оборот не начинается."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    executor = _SpinningExecutor([_InvalidHandle("снята")])
    alive = iter([True, False])

    survived = module._spin_through_destroyed_entities(
        executor, logger, lambda: next(alive), _InvalidHandle, _ticking_clock(1.0)
    )

    assert survived == 1 and executor.spins == 1


@pytest.mark.unit
def test_spin_gives_up_on_a_burst_of_destroyed_entities(monkeypatch):
    """Одиннадцать случаев за две секунды — не гонка одного тула, а петля: исключение уходит наверх."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    burst = module._DESTROYED_ENTITY_BURST
    executor = _SpinningExecutor([_InvalidHandle("снята")] * (burst + 5))

    with pytest.raises(_InvalidHandle):
        module._spin_through_destroyed_entities(executor, logger, lambda: True, _InvalidHandle, _ticking_clock(0.01))

    assert executor.spins == burst + 1
    assert len(logger.warning_messages) == burst
    assert len(logger.error_messages) == 1 and "не гонка" in logger.error_messages[0]


@pytest.mark.unit
def test_spin_counts_the_burst_inside_the_window_only(monkeypatch):
    """Те же случаи, но реже окна: каждый — отдельная гонка, сервер переживает все."""
    module = _load_mcp_server_module(monkeypatch)
    logger = _FakeLogger()
    burst = module._DESTROYED_ENTITY_BURST
    executor = _SpinningExecutor([_InvalidHandle("снята")] * (burst + 5))

    survived = module._spin_through_destroyed_entities(
        executor, logger, lambda: True, _InvalidHandle, _ticking_clock(module._DESTROYED_ENTITY_WINDOW_S + 0.1)
    )

    assert survived == burst + 5 and logger.error_messages == []


# ---------------------------------------------------------------------------
# Issue #1229 — /voice/tts/provider_state (фактический провайдер TTS)
# ---------------------------------------------------------------------------


@pytest.mark.unit
def test_tts_provider_state_updates_actual_provider(monkeypatch):
    """tts_node публикует фактического провайдера после фолбека → mcp_server
    запоминает его для валидации голосов в speak_text/set_voice."""
    module = _load_mcp_server_module(monkeypatch)
    server = _FakeServer()
    server.actual_tts_provider = None

    msg = module.String()
    msg.data = '{"provider": "yandex", "voice": "anton", "reason": "provider_dead"}'
    module.MCPServer._on_tts_provider_state(server, msg)

    assert server.actual_tts_provider == "yandex"


@pytest.mark.unit
@pytest.mark.parametrize("payload,voice", [
    # реплика ТАРС своим голосом (голоса по агенту): голос робота - выбор владельца, не голос последней реплики
    ('{"provider": "minimax", "voice": "Russian_ReliableMan", "robot_voice": "English_Jovialman", '
     '"reason": "synthesis_ok"}', "English_Jovialman"),
    # старый tts_node без robot_voice - как раньше, по voice
    ('{"provider": "yandex", "voice": "anton", "reason": "startup"}', "anton"),
])
def test_tts_provider_state_takes_the_robot_voice(monkeypatch, payload, voice):
    """Песня личности и проверка «голос и так обычный» (``actual_tts_voice``) - голосом робота, а не ТАРС."""
    module = _load_mcp_server_module(monkeypatch)
    server = _FakeServer()
    msg = module.String()
    msg.data = payload
    module.MCPServer._on_tts_provider_state(server, msg)
    assert server.actual_tts_voice == voice


@pytest.mark.unit
def test_tts_provider_state_ignores_empty_payload(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)
    server = _FakeServer()
    server.actual_tts_provider = None

    msg = module.String()
    msg.data = "not-json"
    module.MCPServer._on_tts_provider_state(server, msg)
    assert server.actual_tts_provider is None

    msg2 = module.String()
    msg2.data = ""
    module.MCPServer._on_tts_provider_state(server, msg2)
    assert server.actual_tts_provider is None


# #3614: сторож простоя старого пути (``_run_music_watchdog`` → ``auto_stop_idle_music``) удалён вместе с
# ``MusicManager``: его часы ставил только ``execute_music_code``, у движка v2 он молчал.


@pytest.mark.unit
def test_old_music_watchdog_is_gone(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)
    assert not hasattr(module.MCPServer, "_run_music_watchdog")
    source = (Path(__file__).resolve().parents[1] / "rob_box_mcp_tools" / "mcp_server.py").read_text(encoding="utf-8")
    assert "MUSIC_WATCHDOG" not in source and "MusicManager" not in source


# ── ADR-0149 / ADR-0150 PR-7c ч.4б — стоп деки движка через её владельца ─────────────
# Топика уборки музыки (и мягких причин «конец речи») больше нет: жёсткие стопы диалога v1 («новая сессия»,
# стоп-команда при пустом ответе LLM) идут тулами dj_set(stop) + stop_music (test_issue_3700_music_stops_by_owner).


class _Deck:
    """Владелец деки: играет / не играет, помнит причину стопа."""

    def __init__(self, playing):
        self.playing = playing
        self.stopped = []

    def is_playing(self):
        return self.playing

    def stop(self, reason="user_stop"):
        self.stopped.append(reason)
        self.playing = False
        return {"ok": True, "track_id": "t1"}


class _DjSet:
    def __init__(self):
        self.closed = []
        self.running = False

    def close_set(self, reason):
        self.closed.append(reason)


@pytest.mark.unit
def test_stop_deck_closes_the_set_and_stops_the_deck_through_its_owner(monkeypatch):
    """Стоп закрывает сет и снимает деку у владельца, а не за его спиной (Renardo мимо ``PlayerOwner``)."""
    module = _load_mcp_server_module(monkeypatch)
    server = _FakeServer()
    server._player_owner = _Deck(True)
    server._dj_set_tool = _DjSet()

    module.MCPServer._stop_deck(server, "stop_music")

    assert server._dj_set_tool.closed == ["stop_music"]
    assert server._player_owner.stopped == ["stop_music"]
