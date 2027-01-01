#!/usr/bin/env python3
"""Integration tests for the Telegram <-> ROS 2 bridge (Phase 6 v2 / W9).

After W8 ``rob_box_telegram.telegram_node.TelegramNode`` is a thin ROS 2
input bridge that forwards Telegram messages into the dialogue pipeline and
keeps camera frames available to Telegram handlers:

    Telegram user --text/voice--> /voice/stt/utterance         (dialogue in)
    CompressedImage topics      -> in-memory CameraCache     (camera frames)

The node subscribes to ``/dialog/output`` and sends the telegram agent's reply
into its chat (PR-12a #3706; queue-based since t_aad8e224).

These tests cover the W9 acceptance criteria from
плана GSD 06-03 (каталог ``.planning/`` удалён, ADR-0163 — см. git-историю):

    1. Telegram message -> published to /voice/stt/utterance (with [TG:chat_id] source marker)
    2. Telegram node subscribes to the dialogue/TTS response topic and echoes to the chat
    3. Camera image -> forwarded to appropriate topic (CameraCache update)
    4. Telegram bot starts (mock Application builder)
    5. VPN connectivity (skipped — no container in CI; see skipVPN)

The test environment has neither ``rclpy`` nor ``python-telegram-bot``
installed, so both stacks are injected as fakes into ``sys.modules``
before the node module is imported. ``rclpy.node.Node`` is replaced
with a stub that records ``create_publisher`` / ``create_subscription``
calls so the bridge can be exercised without spinning a real DDS
discovery. The ``telegram.ext.Application.builder()`` chain is wired to
an ``AsyncMock`` so the bot startup path runs end-to-end without
hitting the Telegram API.

No real network, no real LLM, no real Telegram — everything goes through
``unittest.mock``.
"""

from __future__ import annotations

import asyncio
import importlib
import json
import os
import sys
import tempfile
import threading
import types
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, MagicMock, patch

# ``StdString`` (provided by the rclpy stub injected at first import) is
# resolved lazily inside the test class, so a top-level import is not
# needed here.


# ─────────────────────────────────────────────────────────────────────────
# Fake rclpy / telegram modules
#
# Must run BEFORE ``rob_box_telegram.telegram_node`` is imported; the node
# pulls in rclpy.node.Node, rclpy.qos.*, sensor_msgs, nav_msgs, std_msgs
# and telegram.ext.* at module load time.
# ─────────────────────────────────────────────────────────────────────────


_STD_STRING_CLS = None  # set by _install_fake_rclpy() so tests can build msgs


def _install_fake_rclpy() -> None:
    """Inject a minimal rclpy shim so telegram_node can be imported."""

    if "rclpy" in sys.modules:
        return

    rclpy = types.ModuleType("rclpy")
    callback_groups = types.ModuleType("rclpy.callback_groups")
    node_mod = types.ModuleType("rclpy.node")
    qos_mod = types.ModuleType("rclpy.qos")

    class _Reliability:
        BEST_EFFORT = "best_effort"
        RELIABLE = "reliable"

    class _History:
        KEEP_LAST = "keep_last"

    class _Durability:
        TRANSIENT_LOCAL = "transient_local"
        # AV-23 (issue #1915): _VOICE_IN_QOS у рации — volatile, чтобы
        # sound_node не доигрывал stale-чанки после разрыва. Заглушка
        # обязана знать оба значения, иначе импорт telegram_node падает
        # здесь, а не в рации.
        VOLATILE = "volatile"

    class QoSProfile:
        def __init__(self, reliability=None, history=None, depth=10, durability=None):
            self.reliability = reliability
            self.history = history
            self.depth = depth
            self.durability = durability

    class _CallbackGroup:
        pass

    class ReentrantCallbackGroup(_CallbackGroup):
        pass

    # Expose QoS factory + policy enums on the qos module so the bridge
    # can build QoS profiles the same way it does at runtime.
    qos_mod.QoSProfile = QoSProfile
    qos_mod.ReliabilityPolicy = _Reliability
    qos_mod.HistoryPolicy = _History
    qos_mod.DurabilityPolicy = _Durability

    class Node:
        """Recording stand-in for rclpy.node.Node."""

        def __init__(self, name: str):
            self._created_publishers: list = []
            self._created_subscriptions: list = []
            self._declared_parameters: dict = {}
            # Fake logger that captures calls without printing.
            self.get_logger = MagicMock()

        def declare_parameter(self, name, default_value=None):
            # emulate rclpy.Parameter declaration behaviour
            self._declared_parameters[name] = default_value
            return types.SimpleNamespace(value=default_value)

        def get_parameter(self, name):
            value = self._declared_parameters.get(name)
            return types.SimpleNamespace(value=value)

        def get_clock(self):
            # stamp SpeechRequest (speech_client.say): тип Time той сборки msgs, что под рукой.
            from rob_box_dialog_msgs.msg import SpeechRequest

            stamp = type(SpeechRequest().stamp)()
            return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))

        def create_publisher(self, msg_type, topic, qos_profile=None, **_):
            pub = MagicMock(name=f"Pub[{topic}]")
            pub.topic = topic
            pub.msg_type = msg_type
            pub.qos = qos_profile
            # Track every .publish() call on the spy.
            pub.publish = MagicMock(side_effect=self._record_publish(topic))
            self._created_publishers.append(pub)
            return pub

        def create_subscription(self, msg_type, topic, callback, qos_profile=None,
                                callback_group=None, **_):
            sub = MagicMock(name=f"Sub[{topic}]")
            sub.topic = topic
            sub.msg_type = msg_type
            sub.callback = callback
            sub.qos = qos_profile
            sub.callback_group = callback_group
            self._created_subscriptions.append(sub)
            return sub

        def destroy_subscription(self, sub):
            self._created_subscriptions.remove(sub)
            return True

        def create_timer(self, period, callback, callback_group=None, **_):
            timer = MagicMock(name=f"Timer[{period}]")
            timer.callback = callback
            return timer

        def _record_publish(self, topic):
            calls: list = []

            def _capture(msg):
                calls.append((topic, msg))

            return _capture

    node_mod.Node = Node

    callback_groups.ReentrantCallbackGroup = ReentrantCallbackGroup

    def _init(args=None):
        return None

    def _ok():
        return True

    def _shutdown():
        return None

    def _spin(_node):
        return None

    def _try_shutdown():
        return None

    rclpy.init = _init
    rclpy.ok = _ok
    rclpy.shutdown = _shutdown
    rclpy.spin = _spin
    rclpy.try_shutdown = _try_shutdown

    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = node_mod
    sys.modules["rclpy.callback_groups"] = callback_groups
    sys.modules["rclpy.qos"] = qos_mod

    # rclpy.message_conversion_sets is referenced by some rosidl adapters;
    # the bridge does not import it directly, but a stub avoids surprises.
    sys.modules.setdefault("rclpy.message_conversion_sets",
                           types.ModuleType("rclpy.message_conversion_sets"))

    # ROS 2 message modules — minimal stand-ins for the ones telegram_node
    # imports. Each carries the attribute the bridge actually accesses.
    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")

    class String:
        def __init__(self):
            self.data = ""
    std_msgs_msg.String = String
    std_msgs_msg.Bool = type("Bool", (), {"data": False})
    std_msgs.msg = std_msgs_msg
    sys.modules["std_msgs"] = std_msgs
    sys.modules["std_msgs.msg"] = std_msgs_msg

    # ADR-0150 PR-2: telegram_node публикует типизированный Utterance;
    # класс строится из настоящего rob_box_dialog_msgs/msg/Utterance.msg.
    from rob_box_core.msg_stub import install_dialog_msgs_stub
    install_dialog_msgs_stub()

    # Expose the stub String class at module scope so tests can build
    # ``std_msgs.msg.String`` messages without re-importing.
    globals()["_STD_STRING_CLS"] = String  # noqa: F841 — late binding for tests

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")

    class CompressedImage:
        def __init__(self):
            self.data = b""
            self.format = ""
    sensor_msgs_msg.CompressedImage = CompressedImage
    sensor_msgs.msg = sensor_msgs_msg
    sys.modules["sensor_msgs"] = sensor_msgs
    sys.modules["sensor_msgs.msg"] = sensor_msgs_msg

    nav_msgs = types.ModuleType("nav_msgs")
    nav_msgs_msg = types.ModuleType("nav_msgs.msg")

    class OccupancyGrid:
        def __init__(self):
            self.data = []
    nav_msgs_msg.OccupancyGrid = OccupancyGrid
    nav_msgs.msg = nav_msgs_msg
    sys.modules["nav_msgs"] = nav_msgs
    sys.modules["nav_msgs.msg"] = nav_msgs_msg

    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs_msg = types.ModuleType("geometry_msgs.msg")

    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
    geometry_msgs_msg.Twist = Twist
    geometry_msgs.msg = geometry_msgs_msg
    sys.modules["geometry_msgs"] = geometry_msgs
    sys.modules["geometry_msgs.msg"] = geometry_msgs_msg

    # Expose the String class at module scope for tests that need it.
    globals()["_STD_STRING_CLS"] = String  # noqa: F841 — late binding for tests


def _install_fake_telegram() -> None:
    """Inject a minimal python-telegram-bot shim."""

    if "telegram" in sys.modules:
        return

    telegram_mod = types.ModuleType("telegram")
    ext_mod = types.ModuleType("telegram.ext")

    class Update:
        pass

    class ContextTypes:
        DEFAULT_TYPE = object

    class InlineKeyboardButton:
        def __init__(self, text, callback_data=None):
            self.text = text
            self.callback_data = callback_data

    class InlineKeyboardMarkup:
        def __init__(self, inline_keyboard):
            self.inline_keyboard = inline_keyboard

    class _Filters:
        VOICE = "voice"
        TEXT = "text"
        COMMAND = "command"

        def __and__(self, other):
            return ("and", self, other)

        def __invert__(self):
            return ("not", self)

    filters = _Filters()

    class _Handler:
        def __init__(self, *args, **kwargs):
            self.args = args
            self.kwargs = kwargs

    class CommandHandler(_Handler):
        pass

    class MessageHandler(_Handler):
        pass

    class CallbackQueryHandler(_Handler):
        pass

    class TypeHandler(_Handler):
        pass

    class _ApplicationBuilder:
        """Minimal stand-in for ``Application.builder().token(...).build()``."""

        def __init__(self):
            self._token = None
            self._application = MagicMock(name="Application")
            self._application.bot = MagicMock(name="Application.bot")
            self._application.bot_data = {}
            self._application.bot.send_message = AsyncMock(
                name="Application.bot.send_message")
            self._application.add_handler = MagicMock()
            self._application.initialize = AsyncMock()
            self._application.start = AsyncMock()
            self._application.stop = AsyncMock()
            self._application.shutdown = AsyncMock()
            self._application.updater = MagicMock()
            self._application.updater.start_polling = AsyncMock()
            self._application.updater.stop = AsyncMock()
            self._application._loop = asyncio.new_event_loop()
            self._call_counts: dict = {"builder": 0, "token": 0}

        def token(self, value):
            self._token = value
            self._call_counts["token"] += 1
            return self

        def build(self):
            self._call_counts["builder"] += 1
            return self._application

    class _Application:
        @staticmethod
        def builder():
            return _ApplicationBuilder()

    ext_mod.Application = _Application
    ext_mod.CommandHandler = CommandHandler
    ext_mod.MessageHandler = MessageHandler
    ext_mod.CallbackQueryHandler = CallbackQueryHandler
    ext_mod.TypeHandler = TypeHandler
    ext_mod.ContextTypes = ContextTypes
    ext_mod.filters = filters

    telegram_mod.Update = Update
    telegram_mod.InlineKeyboardButton = InlineKeyboardButton
    telegram_mod.InlineKeyboardMarkup = InlineKeyboardMarkup

    error_mod = types.ModuleType("telegram.error")

    class TimedOut(Exception):
        pass

    class NetworkError(Exception):
        pass

    error_mod.TimedOut = TimedOut
    error_mod.NetworkError = NetworkError

    sys.modules["telegram"] = telegram_mod
    sys.modules["telegram.ext"] = ext_mod
    sys.modules["telegram.error"] = error_mod

    # numpy / PIL are pulled in by handlers/commands.py — keep them
    # non-functional (we never invoke a handler in these tests), but make
    # the import succeed.
    sys.modules.setdefault("numpy", types.ModuleType("numpy"))
    pil_mod = types.ModuleType("PIL")
    pil_image = MagicMock()
    pil_mod.Image = pil_image
    sys.modules.setdefault("PIL", pil_mod)

    # ``voice_processor`` is imported transitively by ``telegram_node``
    # via ``handlers.messages``. It declares ``import aiohttp`` at module
    # top — stub it so the import chain succeeds in this no-network env.
    aiohttp_mod = types.ModuleType("aiohttp")
    aiohttp_mod.ClientSession = MagicMock()
    aiohttp_mod.ClientTimeout = MagicMock()
    sys.modules.setdefault("aiohttp", aiohttp_mod)


def _load_telegram_node_module():
    """(Re)import ``rob_box_telegram.telegram_node`` with fresh stubs."""

    _install_fake_rclpy()
    _install_fake_telegram()
    sys.modules.pop("rob_box_telegram.telegram_node", None)
    sys.modules.pop("rob_box_telegram.camera_cache", None)
    sys.modules.pop("rob_box_telegram.handlers.commands", None)
    sys.modules.pop("rob_box_telegram.handlers.callbacks", None)
    sys.modules.pop("rob_box_telegram.handlers.messages", None)
    sys.modules.pop("rob_box_telegram.auth", None)
    sys.modules.pop("rob_box_telegram.keyboard_layouts", None)
    sys.modules.pop("rob_box_telegram.voice_processor", None)
    sys.modules.pop("rob_box_telegram", None)
    return importlib.import_module("rob_box_telegram.telegram_node")


# ─────────────────────────────────────────────────────────────────────────
# Tests
# ─────────────────────────────────────────────────────────────────────────


class TestTelegramBridge(unittest.IsolatedAsyncioTestCase):
    """Integration coverage for the W9 acceptance criteria.

    Each test gets a fresh TelegramNode whose ``_start_telegram_bot``
    is patched to a no-op (the bot-loop logic is exercised separately
    in :class:`TestTelegramBotStartup`). That keeps these tests focused
    on the bridge data path without spinning a real thread or asyncio
    loop.
    """

    _TOKEN = "test-token-123456"

    def setUp(self) -> None:
        self._node_mod = _load_telegram_node_module()
        # Make sure no previous test's env var leaks in.
        os.environ["TELEGRAM_BOT_TOKEN"] = self._TOKEN
        # Avoid touching the threading.Thread bot loop during init.
        # The patched attribute replaces the *unbound* method, so when
        # called as ``self._start_telegram_bot(token)`` the lambda
        # receives both ``self`` and ``token``.
        self._start_patch = patch.object(
            self._node_mod.TelegramNode,
            "_start_telegram_bot",
            lambda self, token: None,
        )
        self._start_patch.start()
        self.node = self._node_mod.TelegramNode()

    def tearDown(self) -> None:
        self._start_patch.stop()
        os.environ.pop("TELEGRAM_BOT_TOKEN", None)

    # ── helpers ────────────────────────────────────────────────────────

    def _publisher_for(self, topic: str):
        for pub in self.node._created_publishers:
            if pub.topic == topic:
                return pub
        raise AssertionError(f"No publisher registered for {topic}")

    def _subscription_for(self, topic: str):
        for sub in self.node._created_subscriptions:
            if sub.topic == topic:
                return sub
        raise AssertionError(f"No subscription registered for {topic}")

    # ── Test 1: Telegram message → /voice/stt/utterance (Utterance) ───

    def test_empty_text_is_not_published(self) -> None:
        """Пустая реплика диалогу не уходит."""
        self.node.forward_to_stt("", chat_id=42)
        self._publisher_for("/voice/stt/utterance").publish.assert_not_called()

    def test_forward_to_stt_adds_source_marker(self) -> None:
        """``forward_to_stt(text, chat_id=...)`` кладёт источник и chat_id в
        поля (issue #1195, ADR-0150 PR-2), текст остаётся без префикса
        ``[TG:id]``."""
        from rob_box_dialog_msgs.msg import Utterance

        pub = self._publisher_for("/voice/stt/utterance")

        self.node.forward_to_stt("продолжай", chat_id=-5269346516)

        self.assertEqual(pub.publish.call_count, 1)
        published = pub.publish.call_args.args[0]
        self.assertIsInstance(published, Utterance)
        self.assertEqual(published.text, "продолжай")
        self.assertEqual(published.source, Utterance.SOURCE_TELEGRAM)
        self.assertEqual(published.chat_id, -5269346516)

    def test_a_key_from_the_chat_reaches_neither_the_dialog_nor_the_operator_agent(self) -> None:
        """27.12.2026: ключ Tailscale из чата прошёл в реплику и лёг в журналы голоса и восприятия."""
        body = "x7Q2" * 9
        text = "Клод, поставь: tailscale up --auth-key=" + "tskey-" + "auth-" + body

        self.node.forward_to_stt(text, chat_id=42)
        self.node.publish_avatar_command(text, chat_id=42)

        said = self._publisher_for("/voice/stt/utterance").publish.call_args.args[0].text
        self.assertEqual(said, "Клод, поставь: tailscale up --auth-key=tskey-auth-***")
        command = self._publisher_for("/avatar/command").publish.call_args.args[0].data
        self.assertIn("tskey-auth-***", command)
        self.assertNotIn(body, command)
        logged = " ".join(str(call) for call in self.node.get_logger.return_value.mock_calls)
        self.assertNotIn(body, logged)

    def test_publish_tts_goes_through_speech_client_as_telegram(self) -> None:
        """ADR-0150 PR-3: реплика из Telegram - один SpeechRequest (агент telegram),
        а не JSON в старые голосовые топики (``/voice/tts/*``, ``/voice/dialogue/*``)."""
        topics = [p.topic for p in self.node._created_publishers]
        self.assertEqual([t for t in topics if t.startswith(("/voice/tts/", "/voice/dialogue/"))], [])
        pub = self._publisher_for("/voice/speech/request")

        speech_id = self.node.publish_tts("Всем привет & пока")

        req = pub.publish.call_args.args[0]
        self.assertEqual(req.speech_id, speech_id)
        self.assertEqual(req.agent, "telegram")
        self.assertEqual(req.text, "Всем привет & пока")

    def test_say_speaks_exactly_the_typed_text_once_and_receipt_follows_the_event(self) -> None:
        """#3727: /say - ровно один SpeechRequest с введённым текстом (agent=telegram), никаких других реплик и
        публикаций за ход; итог в чат приходит по SpeechEvent того же speech_id, а не «Озвучиваю» заранее."""
        from unittest.mock import MagicMock

        pub = self._publisher_for("/voice/speech/request")
        others = [p for p in self.node._created_publishers if p.topic != "/voice/speech/request"]
        before = [p.publish.call_count for p in others]
        loop, queue = MagicMock(), MagicMock()
        self.node._telegram_loop, self.node._response_queue = loop, queue

        speech_id = self.node.say_aloud("Привет, мир & пока", receipt_chat_id=7)

        self.assertEqual(pub.publish.call_count, 1)
        req = pub.publish.call_args.args[0]
        self.assertEqual(req.speech_id, speech_id)
        self.assertEqual(req.agent, "telegram")
        self.assertEqual(req.text, "Привет, мир & пока")
        self.assertEqual([p.publish.call_count for p in others], before)
        loop.call_soon_threadsafe.assert_not_called()  # до итога чату ничего не говорим

        sub = self._subscription_for("/voice/speech/event")
        sub.callback(MagicMock(kind=2, speech_id=req.speech_id, reason="", seconds=0.0))  # started
        loop.call_soon_threadsafe.assert_not_called()
        sub.callback(MagicMock(kind=7, speech_id=req.speech_id, reason="unsupported_script", seconds=0.0))
        args = loop.call_soon_threadsafe.call_args.args
        self.assertEqual(args[0], queue.put_nowait)
        self.assertEqual(args[1][0], 7)
        self.assertIn("Не озвучил", args[1][1])

    def test_the_robot_writes_about_its_troubles_to_the_owner(self) -> None:
        """#5396: разговора при этом нет - адрес чата из окружения, того же, что у сторожа здоровья."""
        troubles = {"/battery/notice": "🔋 Батарея садится.", "/hub/notice": "💧 Внутри робота вода.",
                    "/audio/notice": "🔔 Кажется, разбилось стекло."}
        for topic, words in troubles.items():
            with self.subTest(topic):
                loop, queue = MagicMock(), MagicMock()
                self.node._telegram_loop, self.node._response_queue = loop, queue
                notice = MagicMock(data=words)
                with patch.dict(os.environ, {"HEALTH_ALERT_CHAT_ID": "495"}):
                    self._subscription_for(topic).callback(notice)
                loop.call_soon_threadsafe.assert_called_once_with(queue.put_nowait, (495, words, "", "notice"))
                with patch.dict(os.environ, {"HEALTH_ALERT_CHAT_ID": ""}):  # некому: строка в журнал, а не сбой
                    self._subscription_for(topic).callback(notice)
                loop.call_soon_threadsafe.assert_called_once()

    def test_replies_come_from_dialog_output_only(self) -> None:
        """Эха v1 ``/voice/dialogue/response`` нет (#4354 A3), ответ в чат — ``/dialog/output``."""
        topics = [s.topic for s in self.node._created_subscriptions]
        self.assertNotIn("/voice/dialogue/response", topics)
        self.assertIn("/dialog/output", topics)

    def test_say_is_still_verbatim_one_request_and_no_chat_agent_turn(self) -> None:
        """#3727 (PR-12a): /say — ровно один SpeechRequest с введённым текстом, мимо телеграм-агента
        (в /voice/stt/utterance ничего не уходит, LLM не зовётся)."""
        node = self._node_mod.TelegramNode()
        speech = next(p for p in node._created_publishers if p.topic == "/voice/speech/request")
        stt = next(p for p in node._created_publishers if p.topic == "/voice/stt/utterance")
        node.say_aloud("Ровно этот текст", receipt_chat_id=7)
        self.assertEqual(speech.publish.call_count, 1)
        self.assertEqual(speech.publish.call_args.args[0].text, "Ровно этот текст")
        stt.publish.assert_not_called()

    def test_dialog_output_goes_to_its_chat_only(self) -> None:
        """PR-12a (#3706): ответ телеграм-агента (``DialogOutput``) уходит в чат своего ``channel_ref``;
        чужой агент, чужой канал и пустой текст — мимо."""
        from unittest.mock import MagicMock

        node = self._node_mod.TelegramNode()
        loop, queue = MagicMock(), MagicMock()
        node._telegram_loop, node._response_queue = loop, queue
        sub = next(s for s in node._created_subscriptions if s.topic == "/dialog/output")
        out = types.SimpleNamespace
        sub.callback(out(agent="personality", channel_ref="telegram:7", text="мимо", speech_id=""))
        sub.callback(out(agent="telegram", channel_ref="headset:1", text="мимо", speech_id=""))
        sub.callback(out(agent="telegram", channel_ref="telegram:7", text="", speech_id=""))
        loop.call_soon_threadsafe.assert_not_called()
        sub.callback(out(agent="telegram", channel_ref="telegram:7", text="Сейчас 12:30.", speech_id="s1"))
        loop.call_soon_threadsafe.assert_called_once_with(queue.put_nowait, (7, "Сейчас 12:30."))

    async def test_response_echo_worker_sends_message(self) -> None:
        """``_chat_echo_worker`` must consume the queue and call
        ``bot.send_message`` with the routed chat_id."""

        self.node._telegram_loop = asyncio.get_running_loop()
        queue = asyncio.Queue()
        self.node._response_queue = queue
        self.node._telegram_app = self.node._telegram_app or MagicMock(
            name="Application"
        )
        self.node._telegram_app.bot = MagicMock(name="Application.bot")

        sent = asyncio.Event()

        async def _fake_send(**kwargs) -> None:
            sent.set()

        self.node._telegram_app.bot.send_message = AsyncMock(side_effect=_fake_send)

        worker = asyncio.create_task(self.node._chat_echo_worker())
        queue.put_nowait((42, "Привет!"))
        await asyncio.wait_for(sent.wait(), timeout=2.0)
        worker.cancel()
        try:
            await worker
        except asyncio.CancelledError:
            pass

        # #4243: ответ идёт через оформитель чата (HTML, ссылки без карточек), текст короткий - как есть.
        self.node._telegram_app.bot.send_message.assert_awaited_once_with(
            chat_id=42, text="Привет!", parse_mode="HTML", link_preview_options={"is_disabled": True}
        )

    async def test_dialog_output_with_role_and_kind_reaches_the_queue_as_four_items(self) -> None:
        """#4243: реплика героя и подпись шага идут в чат с ``role``/``kind``; обычный ответ - прежней парой."""
        node = self._node_mod.TelegramNode()
        node._telegram_loop, node._response_queue = asyncio.get_running_loop(), asyncio.Queue()
        sub = next(s for s in node._created_subscriptions if s.topic == "/dialog/output")
        out = types.SimpleNamespace
        sub.callback(out(agent="telegram", channel_ref="telegram:7", text="Ты делал бэкап?", speech_id="s", role="Ермил", kind=""))
        sub.callback(out(agent="telegram", channel_ref="telegram:7", text="Думаю…", speech_id="", role="", kind="progress"))
        sub.callback(out(agent="telegram", channel_ref="telegram:7", text="Привет", speech_id="s", role="", kind=""))
        await asyncio.sleep(0)
        got = [node._response_queue.get_nowait() for _ in range(3)]
        self.assertEqual(got, [(7, "Ты делал бэкап?", "Ермил", ""), (7, "Думаю…", "", "progress"), (7, "Привет")])

    async def test_worker_routes_begin_and_progress_to_the_indicator_and_hero_to_a_quote(self) -> None:
        from rob_box_telegram import chat_sender

        node = self.node
        node._telegram_loop = asyncio.get_running_loop()
        queue = asyncio.Queue()
        node._response_queue = queue
        node._telegram_app = MagicMock(name="Application")
        bot = node._telegram_app.bot = MagicMock(name="Application.bot")
        bot.send_message, bot.send_chat_action = AsyncMock(), AsyncMock()
        done = asyncio.Event()

        async def _sent(**kwargs) -> None:
            done.set()

        bot.send_message.side_effect = _sent
        worker = asyncio.create_task(node._chat_echo_worker())
        queue.put_nowait((42, "", "", chat_sender.KIND_BEGIN))
        await asyncio.sleep(0.05)  # индикатор успел сказать «печатает» до ответа
        queue.put_nowait((42, "Думаю…", "", "progress"))
        queue.put_nowait((42, "Ты делал бэкап?", "Ермил", ""))
        await asyncio.wait_for(done.wait(), timeout=2.0)
        worker.cancel()
        try:
            await worker
        except asyncio.CancelledError:
            pass
        bot.send_chat_action.assert_awaited()
        bot.send_message.assert_awaited_once_with(
            chat_id=42, text="<b>Ермил</b>\n<blockquote>Ты делал бэкап?</blockquote>", parse_mode="HTML",
            link_preview_options={"is_disabled": True}
        )

    # ── Test 2: Camera image → forwarded to appropriate topic ─────────

    def test_camera_image_forwarded_to_cache(self) -> None:
        """Each camera subscription must cache the latest compressed frame."""

        cache = self.node.camera_cache
        self.assertEqual(cache.topics, [])
        subs = self.node.camera_subscriptions
        for topic in (self.node.camera_topic, self.node.camera_depth_topic, self.node.camera_up_topic):
            subs.request(topic, timeout_s=0)

        front = self._subscription_for(self.node.camera_topic).callback
        depth = self._subscription_for(self.node.camera_depth_topic).callback
        up = self._subscription_for(self.node.camera_up_topic).callback

        front_msg = _compressed_image(b"\xff\xd8front")
        depth_msg = _compressed_image(b"\xff\xd8depth")
        up_msg = _compressed_image(b"\xff\xd8up")

        front(front_msg)
        depth(depth_msg)
        up(up_msg)

        self.assertEqual(set(cache.topics),
                         {self.node.camera_topic,
                          self.node.camera_depth_topic,
                          self.node.camera_up_topic})
        self.assertEqual(cache.get(self.node.camera_topic), b"\xff\xd8front")
        self.assertEqual(cache.get(self.node.camera_depth_topic), b"\xff\xd8depth")
        self.assertEqual(cache.get(self.node.camera_up_topic), b"\xff\xd8up")

    def test_no_camera_subscription_until_photo_requested(self) -> None:
        """Постоянная подписка держала камеры включёнными (lazy publisher)."""
        topics = {s.topic for s in self.node._created_subscriptions}
        for topic in (self.node.camera_topic, self.node.camera_depth_topic, self.node.camera_up_topic):
            self.assertNotIn(topic, topics)

    async def test_fetch_camera_frame_subscribes_and_waits(self) -> None:
        topic = self.node.camera_topic

        async def _publish_later():
            await asyncio.sleep(0.1)
            self._subscription_for(topic).callback(_compressed_image(b"\xff\xd8late"))

        publisher = asyncio.create_task(_publish_later())
        frame = await self.node.fetch_camera_frame(topic)
        await publisher
        self.assertEqual(frame, b"\xff\xd8late")

    def test_map_grid_subscription_records_payload(self) -> None:
        """Map subscription stores the latest OccupancyGrid on the node."""

        callback = self._subscription_for("/rtabmap/grid_prob_map").callback
        self.assertIsNone(self.node.latest_map_grid)

        grid = _occupancy_grid()
        callback(grid)

        self.assertIs(self.node.latest_map_grid, grid)

    def test_waypoints_subscription_keeps_the_last_list(self) -> None:
        """Точки маршрута для номеров на карте («покажи карту»): последнее сообщение темы как есть."""

        callback = self._subscription_for("/navigation/waypoints").callback
        self.assertIsNone(self.node.latest_waypoints)
        callback(types.SimpleNamespace(data='{"map": "дом", "waypoints": []}'))
        self.assertEqual(self.node.latest_waypoints, '{"map": "дом", "waypoints": []}')

    def test_map_layer_is_kept_for_the_map(self) -> None:
        """Мебель и надписи для той же картинки: последнее сообщение слоя карты как есть."""
        callback = self._subscription_for("/map_layer/items").callback
        self.assertIsNone(self.node.latest_map_layer)
        callback(types.SimpleNamespace(data='{"v": 1, "items": []}'))
        self.assertEqual(self.node.latest_map_layer, '{"v": 1, "items": []}')

    # ── Test 4: Telegram bot starts (mock Application) ────────────────

    def test_start_telegram_bot_is_patched_during_bridge_tests(self) -> None:
        """``_start_telegram_bot`` must be a no-op for the bridge tests.

        ``setUp`` patches ``_start_telegram_bot`` to a lambda so the
        threading + asyncio loop never run during unit tests. This
        assertion guards against regressions (e.g. someone removing
        the patch and accidentally firing real network calls).
        """
        # The patched attribute is a lambda, not the original method.
        original_method = self._node_mod.TelegramNode._start_telegram_bot
        patched = self.node._start_telegram_bot
        self.assertIsNot(patched, original_method)
        # ``patched`` is bound to ``self.node`` (descriptor protocol),
        # so passing the token alone is the production-shaped call.
        self.assertIsNone(patched(self._TOKEN))


class TestMessageDebounce(unittest.IsolatedAsyncioTestCase):
    """Issue #1195 — debounce must not crash on 2+ rapid messages.

    The old implementation stored the timer as ``loop.call_later(...)``
    (an ``asyncio.TimerHandle``) in ``buf["task"]`` and called
    ``buf["task"].done()`` on the second message — TimerHandle has no
    ``.done()`` → AttributeError (visible in telegram-bot logs as "No
    error handlers are registered"). The fix uses ``asyncio.create_task``.
    """

    def setUp(self) -> None:
        self._node_mod = _load_telegram_node_module()
        import rob_box_telegram.auth as auth_module
        import rob_box_telegram.handlers.messages as messages_module

        auth_module._allowed_users = {42}
        # Speed up the debounce window so the test doesn't wait 2s.
        messages_module._DEBOUNCE_DELAY = 0.05
        self.messages = messages_module

    def _make_update_and_context(self, text: str):
        node = MagicMock()
        node.forward_to_stt = MagicMock()

        update = MagicMock()
        update.effective_chat.id = 42
        update.message.text = text
        update.message.set_reaction = AsyncMock()
        update.message.reply_text = AsyncMock()

        context = MagicMock()
        context.bot_data = {"node": node}
        context.user_data = {}
        return update, context, node

    async def test_two_messages_in_a_row_do_not_crash(self) -> None:
        """Two rapid messages must not raise AttributeError and must be
        merged into a single forward after the debounce window."""
        update, context, node = self._make_update_and_context("продолжай")

        await self.messages.text_message_handler(update, context)
        # Second message arrives inside the debounce window — this is the
        # exact line that crashed before (TimerHandle.done()).
        await self.messages.text_message_handler(update, context)

        # The buffer task is a real asyncio.Task now (has .done()/.cancel()).
        buf = context.user_data["msg_buffer"]
        self.assertIsInstance(buf["task"], asyncio.Task)

        await asyncio.sleep(0.15)  # wait past the debounce window

        node.forward_to_stt.assert_called_once()
        args, kwargs = node.forward_to_stt.call_args
        self.assertEqual(args[0], "продолжай\nпродолжай")
        self.assertEqual(kwargs.get("chat_id"), 42)

    async def test_every_message_is_logged_as_tg_in_line_before_debounce(self) -> None:
        """PR-12a (#3706): канал координатора — строка ``[tg-in]`` в логе telegram-bot на каждое сообщение."""
        update, context, node = self._make_update_and_context("Клод, проверь сборку")

        await self.messages.text_message_handler(update, context)

        node.get_logger.return_value.info.assert_any_call(
            "📨 [tg-in] chat_id=42 coordinator=true text=Клод, проверь сборку")

    async def test_single_message_forwarded_with_chat_id(self) -> None:
        """A single message is forwarded with the [TG:] source chat_id."""
        update, context, node = self._make_update_and_context("робот привет")

        await self.messages.text_message_handler(update, context)
        await asyncio.sleep(0.15)

        node.forward_to_stt.assert_called_once()
        args, kwargs = node.forward_to_stt.call_args
        self.assertEqual(args[0], "робот привет")
        self.assertEqual(kwargs.get("chat_id"), 42)


class TestChatStopAndQuote(TestTelegramBridge):
    """#4243: ссылка на сообщение человека, конец хода и кнопка «стоп» — проводка ноды (договор ``chat_refs``)."""

    def _queued(self):
        """Очередь чата как список: что нода положила бы в неё из потока ROS."""
        items: list = []
        loop = MagicMock()
        loop.call_soon_threadsafe.side_effect = lambda put, item: items.append(item)
        self.node._telegram_loop, self.node._response_queue = loop, MagicMock()
        return items

    def test_message_ref_rides_the_utterance_and_the_begin_item(self) -> None:
        from rob_box_telegram import chat_sender

        items = self._queued()
        pub = self._publisher_for("/voice/stt/utterance")
        self.node.forward_to_stt("который час", chat_id=42, message_id=700)
        self.assertEqual(pub.publish.call_args.args[0].utterance_id, "tg:42:700")
        self.assertEqual(items, [(42, "", "", chat_sender.KIND_BEGIN, "tg:42:700")])

    def test_text_without_a_message_id_keeps_the_old_shape(self) -> None:
        # Кнопка меню шлёт текст без сообщения человека: ссылки нет, элемент очереди прежний.
        from rob_box_telegram import chat_sender

        items = self._queued()
        pub = self._publisher_for("/voice/stt/utterance")
        self.node.forward_to_stt("статус", chat_id=42)
        self.assertEqual(pub.publish.call_args.args[0].utterance_id, "")
        self.assertEqual(items, [(42, "", "", chat_sender.KIND_BEGIN)])

    def test_coordinator_call_is_forwarded_but_starts_no_indicator(self) -> None:
        # «Клод …» — координатору: диалог на него не отвечает, и «печатает» висело бы до потолка хода.
        items = self._queued()
        pub = self._publisher_for("/voice/stt/utterance")
        self.node.forward_to_stt("Клод Вектор, проверь сборку", chat_id=42, message_id=701)
        self.assertEqual(pub.publish.call_count, 1)
        self.assertEqual(items, [])

    def test_dialog_output_brings_the_ref_back_and_turn_end_passes_with_empty_text(self) -> None:
        items = self._queued()
        sub = self._subscription_for("/dialog/output")
        out = types.SimpleNamespace
        sub.callback(out(agent="telegram", channel_ref="telegram:42", text="Сейчас 12:30.", speech_id="tg:42:700", role="", kind=""))
        sub.callback(out(agent="telegram", channel_ref="telegram:42", text="Думаю…", speech_id="tg:42:700", role="", kind="progress"))
        sub.callback(out(agent="telegram", channel_ref="telegram:42", text="", speech_id="tg:42:700", role="", kind="turn_end"))
        sub.callback(out(agent="telegram", channel_ref="telegram:42", text="", speech_id="", role="", kind="turn_end"))
        sub.callback(out(agent="telegram", channel_ref="telegram:42", text="Остановил.", speech_id="tg:42:700", role="", kind="stopped"))
        # Поздний итог вне хода: в speech_id обычный id реплики — ссылкой он не становится.
        sub.callback(out(agent="telegram", channel_ref="telegram:42", text="Озвучил (12 с).", speech_id="0b5c1f3e9a7d", role="", kind=""))
        self.assertEqual(items, [
            (42, "Сейчас 12:30.", "", "", "tg:42:700"),
            (42, "Думаю…", "", "progress", "tg:42:700"),
            (42, "", "", "turn_end", "tg:42:700"),
            (42, "", "", "turn_end"),
            (42, "Остановил.", "", "stopped", "tg:42:700"),
            (42, "Озвучил (12 с)."),
        ])

    def test_stop_request_goes_to_the_dialog_host_and_clears_the_indicator(self) -> None:
        from rob_box_telegram import chat_refs, chat_sender

        items = self._queued()
        pub = self._publisher_for(chat_refs.STOP_TOPIC)
        self.node.request_chat_stop(42)
        self.assertEqual(pub.publish.call_args.args[0].data, "telegram:42")
        self.assertEqual(items, [(42, "", "", chat_sender.KIND_STOP)])

    def test_last_incoming_message_is_remembered_per_chat(self) -> None:
        incoming = self.node.incoming
        incoming.note(42, 700)
        incoming.note(42, 699)  # правка старого сообщения не откатывает счётчик
        incoming.note(7, 5)
        incoming.note(42, "мусор")
        self.assertEqual((incoming.last(42), incoming.last(7), incoming.last(1)), (700, 5, 0))

    async def test_worker_quotes_the_answer_only_when_the_human_wrote_after_the_question(self) -> None:
        node = self.node
        node._telegram_loop = asyncio.get_running_loop()
        queue = asyncio.Queue()
        node._response_queue = queue
        node._telegram_app = MagicMock(name="Application")
        bot = node._telegram_app.bot = MagicMock(name="Application.bot")
        bot.send_message, bot.send_chat_action = AsyncMock(), AsyncMock()
        bot.do_api_request = AsyncMock(side_effect=RuntimeError("rich выключен в тесте"))
        first_sent, second_sent = asyncio.Event(), asyncio.Event()

        async def _sent(**kwargs) -> None:
            (second_sent if first_sent.is_set() else first_sent).set()

        bot.send_message.side_effect = _sent
        node.incoming.note(42, 700)
        worker = asyncio.create_task(node._chat_echo_worker())
        queue.put_nowait((42, "Сейчас 12:30.", "", "", "tg:42:700"))  # ответ сразу под вопросом
        await asyncio.wait_for(first_sent.wait(), timeout=2.0)
        node.incoming.note(42, 701)
        node.incoming.note(42, 705)  # пока шёл второй ход, человек написал ещё
        queue.put_nowait((42, "Заряд 80 %.", "", "", "tg:42:701"))
        await asyncio.wait_for(second_sent.wait(), timeout=2.0)
        worker.cancel()
        try:
            await worker
        except asyncio.CancelledError:
            pass
        first, second = (call.kwargs for call in bot.send_message.await_args_list)
        self.assertNotIn("reply_parameters", first)
        self.assertEqual(second["reply_parameters"], {"message_id": 701, "allow_sending_without_reply": True})

    async def test_worker_routes_turn_end_and_stop_to_the_indicator(self) -> None:
        from rob_box_telegram import chat_refs, chat_sender

        calls: list = []

        class Sender:
            bot = None

            def begin(self, chat_id, ref=""):
                calls.append(("begin", chat_id, ref))

            async def turn_ended(self, chat_id, ref=""):
                calls.append(("turn_ended", chat_id, ref))

            async def stop(self, chat_id):
                calls.append(("stop", chat_id))
                return True

            async def deliver(self, chat_id, text, role="", ref=""):
                calls.append(("deliver", chat_id, text, role, ref))

        dispatch = self._node_mod._dispatch
        sender = Sender()
        await dispatch(sender, 42, "", "", chat_sender.KIND_BEGIN, None, "tg:42:700")
        await dispatch(sender, 42, "", "", chat_refs.TURN_END_KIND, None, "tg:42:700")
        await dispatch(sender, 42, "", "", chat_sender.KIND_STOP)
        await dispatch(sender, 42, "Остановил.", "", chat_refs.STOPPED_KIND, None, "tg:42:700")
        self.assertEqual(calls, [
            ("begin", 42, "tg:42:700"),
            ("turn_ended", 42, "tg:42:700"),
            ("stop", 42),
            ("deliver", 42, "Остановил.", "", "tg:42:700"),
        ])

    async def test_a_song_of_the_robot_leaves_the_topic_as_a_file_not_as_text(self) -> None:
        """#5542: ``DialogOutput(kind=song)`` - из топика в очередь чата, оттуда в ``send_audio``, а не JSON текстом."""
        from rob_box_telegram import chat_sender, song_file

        items, track_id = self._queued(), "a" * song_file.ID_LENGTH
        payload = json.dumps({"id": track_id, "title": "Снег во дворе"}, ensure_ascii=False)
        self._subscription_for("/dialog/output").callback(types.SimpleNamespace(
            agent="telegram", channel_ref="telegram:42", text=payload, speech_id="", role="", kind=song_file.SONG_KIND))
        [item] = items
        bot = MagicMock(name="Application.bot", send_audio=AsyncMock(), send_message=AsyncMock())
        with tempfile.TemporaryDirectory() as cache, patch.object(song_file, "LIBRARY", Path(cache)):
            (Path(cache) / track_id).mkdir()
            (Path(cache) / track_id / "track.mp3").write_bytes(b"mp3")
            await self._node_mod._dispatch(chat_sender.ChatSender(bot, rich=False), *item)
        sent = bot.send_audio.await_args.kwargs
        self.assertEqual((sent["chat_id"], sent["audio"], sent["title"]), (42, b"mp3", "Снег во дворе"))
        bot.send_message.assert_not_awaited()

    async def _photo_of(self, body: dict):
        """``DialogOutput(kind=photo)`` из топика в очередь чата, её работник - боту; вернуть, у кого взят снимок."""
        from rob_box_telegram import camera_photo, item_photo, person_photo

        async def inline(call, *args):
            return call(*args)

        def owner(name, *reply):
            return lambda _node: lambda photo_id: asked.append((name, photo_id)) or reply

        items, asked = self._queued(), []
        self._subscription_for("/dialog/output").callback(types.SimpleNamespace(
            agent="telegram", channel_ref="telegram:42", text=json.dumps(body), speech_id="", role="",
            kind="photo"))
        with (
            patch.object(asyncio, "to_thread", inline),
            patch.object(person_photo, "ros_fetch", owner("faces", True, "", b"face")),
            patch.object(item_photo, "ros_fetch", owner("map", b"item", "")),
            patch.object(camera_photo, "ros_fetch", owner("camera", b"live", "")),
        ):
            bot = await self._spoken(*items)
        return asked, bot.send_photo.await_args.kwargs["photo"]

    async def test_photo_of_a_map_item_comes_from_the_map_and_of_a_face_from_the_faces(self) -> None:
        """#4369: снимок предмета хранит слой карты, снимок лица - владелец лиц; различает их ``kind`` в JSON."""
        item = await self._photo_of({"id": "couch-1", "caption": "диван Барсик", "kind": "map_item"})
        face = await self._photo_of({"id": "fff371fe", "caption": "знакомый"})
        self.assertEqual(item, ([("map", "couch-1")], b"item"))
        self.assertEqual(face, ([("faces", "fff371fe")], b"face"))

    async def test_live_photo_comes_from_the_camera_of_the_bot_itself(self) -> None:
        """«Пришли фото»: какую камеру снять, назвал тул ``camera_photo``."""
        live = await self._photo_of({"id": "front", "caption": "📸 Фронтальная камера", "kind": "camera"})
        self.assertEqual(live, ([("camera", "front")], b"live"))

    # ── #3868: вопрос «Маршрут: … Поехали?» и его кнопки ─────────────────

    ROUTE_QUESTION = (42, "Маршрут: столовая, потом аудитория 101. Поехали?", "", "ask", "tg:42:700")

    async def _spoken(self, *items):
        """Прогнать элементы очереди через работника чата; вернуть бота."""
        node = self.node
        node._telegram_loop, queue = asyncio.get_running_loop(), asyncio.Queue()
        node._response_queue = queue
        bot = MagicMock(name="Application.bot")
        bot.send_message = AsyncMock(return_value=types.SimpleNamespace(message_id=900))
        bot.send_chat_action, bot.edit_message_reply_markup = AsyncMock(), AsyncMock()
        bot.send_photo = AsyncMock()
        node._telegram_app = MagicMock(name="Application", bot=bot)
        for item in items:
            queue.put_nowait(item)
        worker = asyncio.create_task(node._chat_echo_worker())
        for _ in range(200):
            await asyncio.sleep(0)
        worker.cancel()
        await asyncio.gather(worker, return_exceptions=True)
        return bot

    async def _press(self, data: str, message_id: int = 900):
        """Нажать кнопку под сообщением бота ``message_id``."""
        from rob_box_telegram import auth
        from rob_box_telegram.handlers import callbacks

        query = MagicMock()
        query.answer, query.edit_message_reply_markup = AsyncMock(), AsyncMock()
        query.data, query.message.chat_id, query.message.message_id = data, 42, message_id
        context = MagicMock(bot_data={"node": self.node})
        with patch.object(auth, "_allowed_users", {42}):
            await callbacks.callback_handler(types.SimpleNamespace(callback_query=query), context)
        return query

    def test_question_of_the_dialogue_reaches_the_queue_with_its_kind(self) -> None:
        items = self._queued()
        chat_id, text, _, kind, ref = self.ROUTE_QUESTION
        self._subscription_for("/dialog/output").callback(types.SimpleNamespace(
            agent="telegram", channel_ref=f"telegram:{chat_id}", text=text, speech_id=ref, role="", kind=kind))
        self.assertEqual(items, [self.ROUTE_QUESTION])

    async def test_button_under_the_question_sends_the_words_of_this_chat_to_the_dialogue(self) -> None:
        from rob_box_telegram import chat_refs, chat_sender, route_ask

        bot = await self._spoken(self.ROUTE_QUESTION)
        self.assertEqual(bot.send_message.await_args.kwargs["reply_markup"], route_ask.ASK_MARKUP)
        query = await self._press(route_ask.GO_CALLBACK)
        said = self._publisher_for("/voice/stt/utterance").publish.call_args.args[0]
        self.assertEqual((said.text, said.chat_id, said.utterance_id), (chat_refs.ROUTE_GO_WORDS, 42, "tg:42:900"))
        query.answer.assert_awaited_once_with()
        query.edit_message_reply_markup.assert_awaited_once_with(reply_markup=chat_sender.STOP_MARKUP)

    async def test_next_message_of_the_human_takes_the_buttons_away(self) -> None:
        from rob_box_telegram import chat_sender, route_ask

        bot = await self._spoken(self.ROUTE_QUESTION, (42, "", "", chat_sender.KIND_BEGIN, "tg:42:701"))
        bot.edit_message_reply_markup.assert_awaited_once_with(chat_id=42, message_id=900, reply_markup=None)
        query = await self._press(route_ask.GO_CALLBACK)  # кнопка нажата раньше, чем пропала с экрана
        query.answer.assert_awaited_once_with(route_ask.CLOSED_TEXT)
        self._publisher_for("/voice/stt/utterance").publish.assert_not_called()

    async def test_stop_takes_away_the_button_of_the_route(self) -> None:
        from rob_box_telegram import chat_sender, route_ask

        await self._spoken(self.ROUTE_QUESTION)
        await self._press(route_ask.GO_CALLBACK)
        bot = await self._spoken((42, "", "", chat_sender.KIND_BEGIN, "tg:42:702"))
        bot.edit_message_reply_markup.assert_not_awaited()  # разговор на ходу «Стоп» не убирает
        bot = await self._spoken((42, "", "", chat_sender.KIND_STOP))
        bot.edit_message_reply_markup.assert_awaited_once_with(chat_id=42, message_id=900, reply_markup=None)


class TestStopUpdates(unittest.IsolatedAsyncioTestCase):
    """#4243: нажатие «стоп» — обновлением ``stopped_message_generation`` (черновик) или инлайн-кнопкой."""

    def setUp(self) -> None:
        _load_telegram_node_module()
        import rob_box_telegram.auth as auth_module
        import rob_box_telegram.handlers.callbacks as callbacks_module
        import rob_box_telegram.handlers.messages as messages_module

        auth_module._allowed_users = {42}
        self.messages, self.callbacks = messages_module, callbacks_module

    @staticmethod
    def _context():
        node = MagicMock()
        context = MagicMock()
        context.bot_data = {"node": node}
        return context, node

    async def test_incoming_message_number_is_noted_before_other_handlers(self) -> None:
        context, node = self._context()
        update = types.SimpleNamespace(
            message=types.SimpleNamespace(message_id=700), effective_chat=types.SimpleNamespace(id=42), api_kwargs={}
        )
        await self.messages.every_update_handler(update, context)
        node.incoming.note.assert_called_once_with(42, 700)
        node.request_chat_stop.assert_not_called()

    async def test_native_stop_on_the_draft_asks_the_node_to_stop_that_chat(self) -> None:
        context, node = self._context()
        update = types.SimpleNamespace(
            message=None, effective_chat=None,
            api_kwargs={"stopped_message_generation": {"chat": {"id": 42, "type": "private"}, "draft_id": 1}},
        )
        await self.messages.every_update_handler(update, context)
        node.request_chat_stop.assert_called_once_with(42)
        node.incoming.note.assert_not_called()

    async def test_stop_from_a_chat_that_is_not_allowed_is_ignored(self) -> None:
        context, node = self._context()
        for stopped in ({"chat": {"id": 777}}, {"chat": {}}, {"chat": {"id": "42"}}, "мусор", None):
            update = types.SimpleNamespace(message=None, effective_chat=None,
                                           api_kwargs={"stopped_message_generation": stopped})
            await self.messages.every_update_handler(update, context)
        node.request_chat_stop.assert_not_called()

    async def test_inline_stop_button_asks_the_node_to_stop_that_chat(self) -> None:
        from rob_box_telegram import chat_sender

        context, node = self._context()
        query = MagicMock()
        query.answer = AsyncMock()
        query.data = chat_sender.STOP_CALLBACK
        query.message.chat_id = 42
        await self.callbacks.callback_handler(types.SimpleNamespace(callback_query=query), context)
        query.answer.assert_awaited_once()
        node.request_chat_stop.assert_called_once_with(42)


class TestTelegramBotStartup(unittest.IsolatedAsyncioTestCase):
    """Smoke test for the real ``_start_telegram_bot`` code path.

    The bot is launched inside ``asyncio.run_coroutine_threadsafe`` on
    the application's event loop. We stub that schedule point so the
    ``Application.builder()`` chain is built end-to-end, the
    ``_run_telegram`` coroutine is collected, but no real socket I/O
    happens.
    """

    _TOKEN = "test-token-startup"

    def setUp(self) -> None:
        self._node_mod = _load_telegram_node_module()
        os.environ["TELEGRAM_BOT_TOKEN"] = self._TOKEN

    def tearDown(self) -> None:
        os.environ.pop("TELEGRAM_BOT_TOKEN", None)

    def test_bot_starts_and_registers_handlers(self) -> None:
        """``TelegramNode()`` must spin up the bot thread without raising.

        The constructor calls ``_start_telegram_bot``, which spawns a
        daemon thread running the asyncio Application loop. Every await
        resolves against an ``AsyncMock`` (installed by the fake
        ``Application.builder()``), so the loop completes synchronously
        — but the daemon thread is still spawned, which is the contract
        the bridge promises: bot runs out-of-band from ROS callbacks.
        """
        node = self._node_mod.TelegramNode()

        # Drain the spawned thread so we don't leak it into the next test.
        for t in threading.enumerate():
            if t.name == "telegram-bot":
                t.join(timeout=2.0)
                break

        # The constructor wired ROS 2 publishers/subscriptions before
        # handing off to the bot thread; that wiring must have run.
        self.assertTrue(node._created_publishers)
        self.assertTrue(node._created_subscriptions)

    def test_missing_token_does_not_raise(self) -> None:
        """A missing token must log an error but never explode."""

        os.environ.pop("TELEGRAM_BOT_TOKEN", None)
        node = self._node_mod.TelegramNode()
        self.assertIsNone(node._telegram_app)


class TestVPNConnectivity(unittest.TestCase):
    """VPN connectivity check — environment-dependent.

    The bridge relies on the container's WireGuard tunnel, which is
    configured at deploy time and has no Python-facing surface that a
    unit test can poke without root access and a real network device.
    """

    @unittest.skip(
        "VPN connectivity requires a live WireGuard tunnel inside the "
        "deployment container — not testable from CI. Skipping per W9 "
        "spec ('if testable, otherwise skip')."
    )
    def test_vpn_endpoint_reachable(self) -> None:
        pass


class TestAvatarCommandResult(unittest.IsolatedAsyncioTestCase):
    """issue #1988 (шаг 4а) — Telegram как consumer /avatar/command_result.

    Ответ ТАРС (summary) уходит оператору в исходный чат тем же echo-путём,
    что диалоговые ответы: ``_on_avatar_command_result`` → _response_queue →
    _chat_echo_worker. Роут по ``request_id='telegram:<chat_id>:<ts_ms>'``.
    """

    def setUp(self) -> None:
        self._node_mod = _load_telegram_node_module()
        os.environ["TELEGRAM_BOT_TOKEN"] = "test-token-123456"
        self._start_patch = patch.object(
            self._node_mod.TelegramNode,
            "_start_telegram_bot",
            lambda self, token: None,
        )
        self._start_patch.start()
        self.node = self._node_mod.TelegramNode()

    def tearDown(self) -> None:
        self._start_patch.stop()
        os.environ.pop("TELEGRAM_BOT_TOKEN", None)

    def _subscription_for(self, topic: str):
        for sub in self.node._created_subscriptions:
            if sub.topic == topic:
                return sub
        raise AssertionError(f"No subscription registered for {topic}")

    def test_node_subscribes_to_avatar_command_result(self) -> None:
        """Telegram слушает /avatar/command_result (DoD #1988)."""
        sub = self._subscription_for("/avatar/command_result")
        self.assertIsNotNone(sub.callback)

    def test_resolve_result_chat_parses_telegram_prefix(self) -> None:
        """'telegram:<chat_id>:<ts>' → chat_id; uuid/quest/битый → None."""
        node = self.node
        self.assertEqual(
            node._resolve_avatar_result_chat("telegram:12345:999"), 12345
        )
        self.assertIsNone(node._resolve_avatar_result_chat("aabbccdd"))
        self.assertIsNone(node._resolve_avatar_result_chat("quest:sid:1"))
        self.assertIsNone(node._resolve_avatar_result_chat("telegram:abc:1"))
        self.assertIsNone(node._resolve_avatar_result_chat(""))

    async def test_result_relays_to_originating_chat(self) -> None:
        """ok-результат → summary уходит в чат из request_id."""
        self.node._telegram_loop = asyncio.get_running_loop()
        self.node._response_queue = asyncio.Queue()
        msg = types.SimpleNamespace(
            data=json.dumps(
                {
                    "request_id": "telegram:777:11",
                    "ok": True,
                    "summary": "Выполнено",
                },
                ensure_ascii=False,
            )
        )
        self.node._on_avatar_command_result(msg)
        await asyncio.sleep(0)
        item = self.node._response_queue.get_nowait()
        self.assertEqual(item, (777, "Выполнено"))

    async def test_error_result_prefixed(self) -> None:
        """fail-результат → summary с префиксом ⚠️."""
        self.node._telegram_loop = asyncio.get_running_loop()
        self.node._response_queue = asyncio.Queue()
        msg = types.SimpleNamespace(
            data=json.dumps(
                {
                    "request_id": "telegram:777:12",
                    "ok": False,
                    "summary": "agent_unavailable",
                }
            )
        )
        self.node._on_avatar_command_result(msg)
        await asyncio.sleep(0)
        item = self.node._response_queue.get_nowait()
        self.assertEqual(item, (777, "⚠️ agent_unavailable"))

    async def test_an_answer_to_another_transport_stays_out_of_the_chats(self) -> None:
        """Живой робот 27.12.2026: ответ ТАРС голосу из шлема уходил в чат, который писал роботу последним."""
        self.node.forward_to_stt("привет", chat_id=42)
        self.node._telegram_loop = asyncio.get_running_loop()
        self.node._response_queue = asyncio.Queue()
        for request_id in ("quest:abc:1766821234567", "aabbccdd", ""):
            msg = types.SimpleNamespace(data=json.dumps({"request_id": request_id, "ok": True, "summary": "Батарея 80 %"}))
            self.node._on_avatar_command_result(msg)
        await asyncio.sleep(0)
        self.assertTrue(self.node._response_queue.empty())

    async def test_empty_summary_dropped(self) -> None:
        """Пустой summary не уходит в чат."""
        self.node._telegram_loop = asyncio.get_running_loop()
        self.node._response_queue = asyncio.Queue()
        msg = types.SimpleNamespace(
            data=json.dumps(
                {"request_id": "telegram:1:1", "ok": True, "summary": "   "}
            )
        )
        self.node._on_avatar_command_result(msg)
        await asyncio.sleep(0)
        self.assertTrue(self.node._response_queue.empty())


# ─────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────


def _compressed_image(payload: bytes):
    msg = types.SimpleNamespace()
    msg.data = payload
    msg.format = "jpeg"
    return msg


def _occupancy_grid():
    msg = types.SimpleNamespace()
    msg.data = []
    return msg


if __name__ == "__main__":
    unittest.main()