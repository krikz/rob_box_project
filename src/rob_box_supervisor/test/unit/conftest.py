"""Mock rclpy + std_srvs + std_msgs для rob_box_supervisor (AV-6).

CI-окружение (Debian без ROS) не имеет rclpy. Этот conftest
подсовывает минимальные fake-модули ДО импорта supervisor_node,
чтобы можно было протестировать:

- создание ``AvatarSupervisor`` (Node-инициализация),
- публикацию ``/avatar/state`` (latched, transient_local),
- сервисы ``AcquireFloor`` / ``ReleaseFloor`` / ``SetAvatarMode``
  (должны отвечать ``success=true / applied=false / reason=…``),
- heartbeat трип → ``/avatar/state`` обновляется.

Паттерн скопирован из ``src/rob_box_voice/test/unit/greeting/conftest.py``
(см. rob_box_voice/test/ros_stubs.py), но расширен под
rclpy.qos, std_srvs.srv и Zenoh-сессию.
"""

from __future__ import annotations

import sys
import types
from typing import Any
from unittest.mock import MagicMock

# Каталог пресетов стиля - профиль робота (ADR-0167 Ш1а-2): у ядра своего нет, путь даёт хост через env (на роботе -
# compose, /config/voice_presets.yaml). Тестам робота - тот же файл из чекаута (CI test_ws: ROB_BOX_REPO_ROOT).
# Ставится ДО импорта rob_box_core.bridge_protocol: белый список читается при импорте.
import os as _os_presets
from pathlib import Path as _Path_presets

_os_presets.environ.setdefault(
    "ROB_BOX_VOICE_PRESETS_YAML",
    str(
        _Path_presets(_os_presets.environ.get("ROB_BOX_REPO_ROOT") or _Path_presets(__file__).resolve().parents[4])
        / "docker" / "sound" / "config" / "voice_presets.yaml"
    ),
)
# Каталог тулов - тоже данные продукта (#4932 шаг 3): на роботе compose даёт /config/tool_catalog.json (env
# ROB_BOX_TOOL_CATALOG), тестам - тот же файл из чекаута; до импорта rob_box_core.tool_catalog (читается на импорте).
# Файла нет - каталог пакета ядра.
_TOOL_CATALOG = (
    _Path_presets(_os_presets.environ.get("ROB_BOX_REPO_ROOT") or _Path_presets(__file__).resolve().parents[4])
    / "docker" / "sound" / "config" / "tool_catalog.json"
)
if _TOOL_CATALOG.is_file():
    _os_presets.environ.setdefault("ROB_BOX_TOOL_CATALOG", str(_TOOL_CATALOG))


def _install_ros_mocks() -> None:  # noqa: C901 — test infra helpers grow with IDL mocks
    # ── rclpy package + sub-modules ───────────────────────────────────
    mock_rclpy = MagicMock()
    mock_rclpy.ok = MagicMock(return_value=True)
    mock_rclpy.init = MagicMock(return_value=None)
    mock_rclpy.shutdown = MagicMock(return_value=None)
    mock_rclpy.spin = MagicMock(return_value=None)

    # ── FakeNode ──────────────────────────────────────────────────────
    class FakePublisher:
        def __init__(self, topic: str, msg_type: Any, qos: Any = None) -> None:
            self.topic = topic
            self.msg_type = msg_type
            self.qos = qos
            # Durability издателя храним явно (см.
            # test_teleop_lock_qos_matches_twist_mux — #4694: twist_mux
            # подписан VOLATILE, transient_local с ним не стыкуется).
            self.durability = (
                getattr(qos, "durability", None) if qos is not None else None
            )
            self.reliability = (
                getattr(qos, "reliability", None) if qos is not None else None
            )
            self.published: list[Any] = []
            # Подписчики, появившиеся ПОСЛЕ публикаций, прошлые сообщения
            # не видят (VOLATILE). #4694.
            self.subscribers: list[Any] = []

        def publish(self, msg: Any) -> None:
            self.published.append(msg)
            for sub in list(self.subscribers):
                sub.on_msg(msg)

    class FakeSubscription:
        def __init__(self, topic: str, callback: Any, msg_type: Any = None) -> None:
            self.topic = topic
            self.callback = callback
            # msg_type хранится, чтобы тесты могли проверить тип подписки
            # (issue #3104: /odom был подписан как String вместо Odometry).
            self.msg_type = msg_type

    class FakeTimer:
        def __init__(self, period: float, callback: Any) -> None:
            self.period = period
            self.callback = callback
            self.cancel = MagicMock()

    class FakeService:
        """Подмена create_service: хранит (name, callback)."""

        def __init__(self, name: str, srv_type: Any, callback: Any) -> None:
            self.name = name
            self.srv_type = srv_type
            self.callback = callback
            self.calls: list[Any] = []

    class FakeNode:
        """Заглушка rclpy.node.Node."""

        def __init__(self, name: str, **kwargs: Any) -> None:
            self._name = name
            self._logger = MagicMock()
            self._parameters: dict[str, Any] = {}
            self._publishers: dict[str, FakePublisher] = {}
            self._subscriptions: list[FakeSubscription] = []
            self._timers: list[FakeTimer] = []
            self._services: list[FakeService] = []

        # ── name / namespace ────────────────────────────────────────────
        def get_name(self) -> str:
            return self._name

        def get_namespace(self) -> str:
            return ""

        # ── logger ─────────────────────────────────────────────────────
        def get_clock(self) -> Any:
            # stamp SpeechRequest (speech_client.say): тип Time той сборки
            # rob_box_dialog_msgs, что под рукой (rosidl в CI отвергает MagicMock).
            from rob_box_dialog_msgs.msg import SpeechRequest

            stamp = type(SpeechRequest().stamp)()
            return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))

        def get_logger(self) -> MagicMock:
            return self._logger

        # ── parameters ─────────────────────────────────────────────────
        def declare_parameter(self, name: str, default: Any = None) -> Any:
            if name not in self._parameters:
                self._parameters[name] = default
            return default

        def get_parameter(self, name: str) -> MagicMock:
            p = MagicMock()
            p.value = self._parameters.get(name)
            return p

        def has_parameter(self, name: str) -> bool:
            return name in self._parameters

        # ── pubs / subs / timers / services ─────────────────────────────
        def create_publisher(self, msg_type: Any, topic: str, qos: Any = 10) -> FakePublisher:
            pub = FakePublisher(topic, msg_type, qos)
            self._publishers[topic] = pub
            return pub

        def create_subscription(self, msg_type: Any, topic: str, callback: Any, qos: int = 10) -> FakeSubscription:
            sub = FakeSubscription(topic, callback, msg_type)
            self._subscriptions.append(sub)
            return sub

        def create_timer(self, period: float, callback: Any) -> FakeTimer:
            t = FakeTimer(period, callback)
            self._timers.append(t)
            return t

        def create_service(self, srv_type: Any, name: str, callback: Any) -> FakeService:
            # Зеркалим rclpy.Node.create_service(): требует ПОЛНЫЙ srv-класс
            # с nested .Request / .Response. Передача «голого» .Request /
            # .Response-объекта приводит к
            # ``RuntimeError: The service type provided is not valid``
            # в реальном ROS 2 (см. issue #1904, e2e-раунды 337..341,
            # карточка t_979f0cb2). До этого фикса mock-rclpy тихо
            # принимал ЛЮБОЙ srv_type, и регрессия «create_service() с
            # AcquireFloor.Request» проскакивала через unit-тесты прямо в
            # прод — нода падала в __init__, docker restart-policy
            # зацикливал её, и e2e не запускался пять раундов подряд.
            # Это структурный test-fidelity guard: однажды вернувшись
            # к передаче ``AcquireFloor.Request`` — любой тест,
            # импортирующий ``AvatarSupervisor``, упадёт с этим же
            # RuntimeError в setUp.
            req_attr = getattr(srv_type, "Request", None)
            resp_attr = getattr(srv_type, "Response", None)
            if req_attr is None or resp_attr is None:
                raise RuntimeError(
                    f"The service type provided is not valid "
                    f"({srv_type!r}), this might be a message or action"
                )
            svc = FakeService(name, srv_type, callback)
            self._services.append(svc)
            return svc

        def create_client(self, srv_type: Any, name: str, **_kwargs: Any) -> MagicMock:
            """Подмена create_client (использовался для записи в чужие
            ROS-параметры — voice-vr 21 / ADR-0080 §2.7 запись удалена,
            метод остался для будущих сервисов)."""
            client = MagicMock()
            client.srv_type = srv_type
            client.srv_name = name
            return client

        def destroy_node(self) -> None:
            for t in self._timers:
                try:
                    t.cancel()
                except Exception:
                    pass
            self._timers.clear()
            self._publishers.clear()
            self._subscriptions.clear()
            self._services.clear()

    mock_rclpy_node = types.SimpleNamespace(Node=FakeNode)

    # ── rclpy.qos (DurabilityPolicy, ReliabilityPolicy, QoSProfile) ────
    class _DurabilityPolicy:
        TRANSIENT_LOCAL = "transient_local"
        VOLATILE = "volatile"

    class _ReliabilityPolicy:
        RELIABLE = "reliable"
        BEST_EFFORT = "best_effort"

    class _QoSProfile:
        def __init__(self, depth: int = 10, **kwargs: Any) -> None:
            self.depth = depth
            for k, v in kwargs.items():
                setattr(self, k, v)

    mock_rclpy_qos = types.SimpleNamespace(
        DurabilityPolicy=_DurabilityPolicy,
        ReliabilityPolicy=_ReliabilityPolicy,
        QoSProfile=_QoSProfile,
    )
    # arbiter_node читает rclpy.qos.ReliabilityPolicy (не from-import).
    # MagicMock на mock_rclpy.qos отдал бы RELIABLE как MagicMock, и
    # проверка VOLATILE+RELIABLE (#4694) не увидела бы строку "reliable".
    mock_rclpy.qos = mock_rclpy_qos

    # ── std_msgs.msg.String ───────────────────────────────────────────
    class FakeStringMsg:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            # Принимаем data=... явно (нужно для set_voice JSON в
            # voice-vr 21 / ADR-0080 §2.7); иначе default "".
            if "data" in kwargs:
                self.data = kwargs["data"]
            elif args:
                self.data = args[0]
            else:
                self.data = ""

    # std_msgs.msg.Bool — добавлено для ADR-0081: avatar_arbiter публикует
    # /teleop_lock как std_msgs/Bool (см. arbiter_node._publish_teleop_locks).
    # twist_mux ожидает именно Bool на lock-топике (см. ADR-0081 R1);
    # String с "true"/"false" на проде НЕ распознаётся.
    class FakeBoolMsg:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            self.data = False

    mock_std_msgs_msg = types.SimpleNamespace(String=FakeStringMsg, Bool=FakeBoolMsg)
    mock_std_msgs = types.SimpleNamespace(msg=mock_std_msgs_msg)

    # ── nav_msgs.msg.Odometry ─────────────────────────────────────────
    # issue #3104: avatar_arbiter подписан на /odom типом nav_msgs/Odometry
    # (издатель на роботе — /rtabmap/icp_odometry). Fake повторяет
    # вложенность pose.pose.position.{x,y,z}, которую читает callback.
    class FakeOdometryMsg:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            position = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
            orientation = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
            pose = types.SimpleNamespace(position=position, orientation=orientation)
            self.pose = types.SimpleNamespace(pose=pose, covariance=[0.0] * 36)
            self.header = types.SimpleNamespace(frame_id="", stamp=None)
            self.child_frame_id = ""

    mock_nav_msgs_msg = types.SimpleNamespace(Odometry=FakeOdometryMsg)
    mock_nav_msgs = types.SimpleNamespace(msg=mock_nav_msgs_msg)

    # ── std_srvs.srv.Trigger ──────────────────────────────────────────
    class FakeTriggerRequest:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            self.data = ""  # Trigger.Request пустой, но оставим поле

    class FakeTriggerResponse:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            self.success = False
            self.message = ""

    class FakeTrigger:
        Request = FakeTriggerRequest
        Response = FakeTriggerResponse

    mock_std_srvs_srv = types.SimpleNamespace(Trigger=FakeTrigger)
    mock_std_srvs = types.SimpleNamespace(srv=mock_std_srvs_srv)

    # ── rob_box_supervisor_msgs (AV-12) ────────────────────────────────
    # mock-rclpy CI не имеет собранного IDL-пакета; без этого mock нода
    # откатится на Trigger fallback и потеряет coverage типизированного
    # контракта (см. supervisor_node._try_load_supervisor_msgs).
    #
    # Типы выровнены с src/rob_box_supervisor_msgs/{srv,msg}/*.{srv,msg}:
    #   srv.AcquireFloor.{Request, Response}
    #   srv.ReleaseFloor.{Request, Response}
    #   srv.SetAvatarMode.{Request, Response}
    #   msg.{TeleopHeartbeat, FloorState, AvatarStateMsg}
    # Объект Request — пустой конструктор + атрибуты после .set_fields()-стиля
    # (в коде нода читает request.client_id / request.floor / request.mode).
    # Объект Response — конструктор без args, поля как bool/string с дефолтами.

    class _SrvRequest:  # noqa: WPS431 — базовый класс
        def __init__(self) -> None:
            for name in getattr(self, "_FIELDS", ()):
                setattr(self, name, _DEFAULT_FOR_FIELD(name))

    class _SrvResponse:  # noqa: WPS431 — базовый класс
        def __init__(self) -> None:
            for name in getattr(self, "_FIELDS", ()):
                setattr(self, name, _DEFAULT_FOR_FIELD(name))

    class _NestedResponse:  # ExecuteCommand.Response.response — вложенный msg
        """Nested Response внутри ``ExecuteCommand.Response``.

        rosidl-сгенерённый код даёт поле ``response`` как экземпляр
        ``Response``-msg, у которого есть свои bool/string-поля. Здесь
        воспроизводим именно эту форму: ``response.response`` — объект
        с атрибутами ``accepted/applied/reason/held_by/actual_mode/
        contacted_service``. Без этого :py:meth:`AvatarSupervisor._on_execute_command`
        упадёт на ``setattr(nested, 'accepted', ...)`` (nested — строка).
        """

        def __init__(self) -> None:
            self.accepted = False
            self.applied = False
            self.reason = ""
            self.held_by = ""
            self.actual_mode = ""
            self.contacted_service = ""

    def _make_srv_type(
        class_name: str,
        request_fields: tuple[str, ...],
        response_fields: tuple[str, ...],
        nested_response_type: Any = None,
    ) -> Any:
        """Создать пару (Request, Response) + ``srv``-класс под mock-rclpy.

        Каждый Request/Response — простой класс с ``__init__`` без args
        и атрибутами-полями. Используем ``type(name, bases, dict)``, а
        не ``types.new_class`` (последний хочет callable exec_body).

        ``nested_response_type`` — если задан, используется как класс
        поля ``response`` в Response (для ExecuteCommand, где response —
        это вложенный msg). Иначе — строка-дефолт.
        """

        class _Req(_SrvRequest):
            _FIELDS = request_fields

        class _Resp(_SrvResponse):
            _FIELDS = response_fields

            def __init__(self) -> None:
                super().__init__()
                if nested_response_type is not None and "response" in response_fields:
                    self.response = nested_response_type()

        cls_dict = {"Request": _Req, "Response": _Resp}
        return type(class_name, (object,), cls_dict)

    def _make_msg_type(class_name: str, fields: tuple[str, ...]) -> Any:
        """Создать msg-класс с конструктором без args + полями."""

        class _Msg(_SrvResponse):
            _FIELDS = fields

        return type(class_name, (object,), {})

    def _default_for_field(name: str) -> Any:
        """Дефолт по типичному IDL-имени: bool → False, uint → 0, string → ""."""
        if name in ("client_id", "floor", "mode", "held_by", "reason", "message", "last_event", "avatar_event", "voice_mode", "contacted_service", "actual_mode"):
            return ""
        if name in ("granted", "success", "applied", "accepted", "emergency"):
            return False
        if name in ("ts_ms", "since_ms", "last_heartbeat_ms"):
            return 0
        if name in ("seq", "version", "kind"):
            return 0
        return ""

    global _DEFAULT_FOR_FIELD  # noqa: PLW0603 — глобалка для вложенных классов
    _DEFAULT_FOR_FIELD = _default_for_field

    # srv-types
    # NB: AcquireFloor / ReleaseFloor / SetAvatarMode — ПОЛНЫЕ srv-классы
    # с nested .Request / .Response, как их генерирует rosidl и как их
    # требует rclpy.Node.create_service(). До фикса карточки t_979f0cb2
    # (issue #1904) supervisor_node регистрировал сервисы через
    # ``self._msgs_types["AcqReq"]`` (= AcquireFloor.Request), и нода
    # падала в ``__init__`` с ``RuntimeError: The service type provided
    # is not valid``. Теперь нода передаёт AcquireFloor (целиком), а
    # mock ``FakeNode.create_service`` (см. выше) валидирует наличие
    # nested .Request / .Response — иначе raise того же RuntimeError,
    # как в реальном rclpy. Это закрывает test-fidelity gap: регрессия
    # «create_service() с .Request вместо полного srv-класса» теперь
    # ловится в unit-тестах, а не в проде после деплоя.
    AcquireFloor = _make_srv_type(
        "AcquireFloor",
        request_fields=("client_id", "floor"),
        response_fields=("granted", "held_by", "reason", "applied"),
    )
    ReleaseFloor = _make_srv_type(
        "ReleaseFloor",
        request_fields=("client_id", "floor"),
        response_fields=("success", "reason", "applied"),
    )
    SetAvatarMode = _make_srv_type(
        "SetAvatarMode",
        request_fields=("client_id", "mode"),
        response_fields=("success", "mode", "reason", "applied"),
    )

    mock_rob_box_supervisor_msgs_srv = types.SimpleNamespace(
        AcquireFloor=AcquireFloor,
        ReleaseFloor=ReleaseFloor,
        SetAvatarMode=SetAvatarMode,
    )

    # msg-types (для Phase 2 / teleop heartbeat / floor state — нужны только
    # для импорта, в Phase 1 не используются, но mock на месте для полноты
    # и под future-тестов AV-13/AV-14).
    TeleopHeartbeat = _make_msg_type("TeleopHeartbeat", ("client_id", "ts_ms", "seq"))
    FloorState = _make_msg_type("FloorState", ("client_id", "since_ms", "last_heartbeat_ms"))
    AvatarStateMsg = _make_msg_type(
        "AvatarStateMsg",
        ("mode", "teleop_floor", "voice_floor", "last_event", "since_ms", "version"),
    )

    # msg-types Phase 1 / issue #2002: Command.msg (union-команда) + Response.msg.
    # Поля и типы выровнены с src/rob_box_supervisor_msgs/{msg,srv}/*.{msg,srv}.
    # ``kind`` приходит как uint8 → дефолт int=0 (см. _default_for_field).
    Command = _make_msg_type(
        "Command",
        (
            "kind",
            "client_id",
            "floor",
            "avatar_event",
            "voice_mode",
            "emergency",
        ),
    )
    Response = _make_msg_type(
        "Response",
        (
            "accepted",
            "applied",
            "reason",
            "held_by",
            "actual_mode",
            "contacted_service",
        ),
    )

    # srv Phase 1: ExecuteCommand — Bridge.execute(Command) (ADR-0051 §2.1).
    # ``response`` — вложенный msg-тип, конструируем через ``_NestedResponse``
    # (выше), чтобы ``response.response.accepted = True`` не падало на
    # ``setattr(str, ...)`` (issue #2002).
    ExecuteCommand = _make_srv_type(
        "ExecuteCommand",
        request_fields=("command",),
        response_fields=("response",),
        nested_response_type=_NestedResponse,
    )

    mock_rob_box_supervisor_msgs_srv = types.SimpleNamespace(
        AcquireFloor=AcquireFloor,
        ReleaseFloor=ReleaseFloor,
        SetAvatarMode=SetAvatarMode,
        ExecuteCommand=ExecuteCommand,
    )

    mock_rob_box_supervisor_msgs_msg = types.SimpleNamespace(
        TeleopHeartbeat=TeleopHeartbeat,
        FloorState=FloorState,
        AvatarStateMsg=AvatarStateMsg,
        Command=Command,
        Response=Response,
    )
    mock_rob_box_supervisor_msgs = types.SimpleNamespace(
        srv=mock_rob_box_supervisor_msgs_srv,
        msg=mock_rob_box_supervisor_msgs_msg,
    )

    # ── register all mocks ────────────────────────────────────────────
    mocks = {
        "rclpy": mock_rclpy,
        "rclpy.node": mock_rclpy_node,
        "rclpy.qos": mock_rclpy_qos,
        "std_msgs": mock_std_msgs,
        "std_msgs.msg": mock_std_msgs_msg,
        "nav_msgs": mock_nav_msgs,
        "nav_msgs.msg": mock_nav_msgs_msg,
        "std_srvs": mock_std_srvs,
        "std_srvs.srv": mock_std_srvs_srv,
        "rob_box_supervisor_msgs": mock_rob_box_supervisor_msgs,
        "rob_box_supervisor_msgs.srv": mock_rob_box_supervisor_msgs_srv,
        "rob_box_supervisor_msgs.msg": mock_rob_box_supervisor_msgs_msg,
    }
    for name, mock in mocks.items():
        sys.modules.setdefault(name, mock)


_install_ros_mocks()

# ADR-0150 PR-3 (#3688): grip/say говорят клиентом речи - нужны rob_box_dialog_msgs
# (настоящий пакет в CI после colcon build, иначе заглушка из .msg).
from rob_box_core.msg_stub import install_dialog_msgs_stub  # noqa: E402

install_dialog_msgs_stub()

try:  # настоящий rosidl-пакет (CI) или заглушка сервиса DialogControl (Windows): v2-путь супервизора (PR-10)
    import rob_box_dialog_msgs.srv  # noqa: F401, E402
except ImportError:
    class _Request:
        ACTION_HOLD, ACTION_RESUME, ACTION_RESET = 0, 1, 2

        def __init__(self, action: int = 0, set_by: str = "", ttl_s: float = 0.0) -> None:
            self.action, self.set_by, self.ttl_s = action, set_by, ttl_s

    _srv = types.ModuleType("rob_box_dialog_msgs.srv")
    _srv.DialogControl = type("DialogControl", (), {"Request": _Request})
    sys.modules["rob_box_dialog_msgs.srv"] = _srv
    sys.modules["rob_box_dialog_msgs"].srv = _srv


import pytest  # noqa: E402


class DialogControlRecorder:
    """Писатель pause/resume личности в тестах: тот же вход ``publish(String JSON)``, что у клиента
    ``/dialog/control``, но без ROS-сервиса — порядок и состав команд видны в ``published``."""

    def __init__(self) -> None:
        self.published: list[Any] = []

    def publish(self, msg: Any) -> None:
        self.published.append(msg)


@pytest.fixture(autouse=True)
def _record_dialog_control_unless_test_uses_client():
    """Тесты каталога проверяют, ЧТО супервизор шлёт личности (pause/resume); сам клиент сервиса
    ``/dialog/control`` (ack, отказ, таймаут) проверяют ``test_dialog_control_client.py`` и
    ``test_supervisor_node.py`` (настоящий писатель взят там при импорте модуля, до подмены)."""
    from unittest.mock import patch  # noqa: PLC0415

    from rob_box_supervisor import supervisor_node  # noqa: PLC0415

    with patch.object(supervisor_node, "_dialogue_control_publisher", lambda _node: DialogControlRecorder()):
        yield


@pytest.fixture(autouse=True)
def _robot_tool_owners(monkeypatch):
    """Срез тулов без переданных владельцев - на владельцах профиля робота, как у хоста ТАРС, который всегда передаёт их
    из профиля (ядро без профиля - без тулов продукта, ADR-0167 Ш1в)."""
    from rob_box_dialog import owners as ow  # noqa: PLC0415
    from rob_box_dialog.profile import load_profile  # noqa: PLC0415

    root = _Path_presets(_os_presets.environ.get("ROB_BOX_REPO_ROOT") or _Path_presets(__file__).resolve().parents[4])
    monkeypatch.setattr(ow, "OWNERS_WITHOUT_PROFILE", load_profile(root / "docker/sound/config/assistant.yaml").owners)
