#!/usr/bin/env python3
"""Пульт «Движение» и ``/avatar``: настоящий узел и настоящие обработчики, подменены только rclpy и Telegram.

Занят ли руль, узел узнаёт из замков ``twist_mux`` (``wheel.py``): в этих тестах их присылает :meth:`MovePadCase.lock`.
Без замка робот считается свободным, как и раньше.

Повод: W8 (b2ed94808) убрал из узла ``max_linear_speed`` / ``max_angular_speed`` / ``move_duration``. Обработчик брал
запасные числа из ``getattr``, ``telegram_bot.yaml`` ни на что не влиял, и ни один тест этого не видел.
"""

from __future__ import annotations

import asyncio
import importlib
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

import yaml

sys.path.insert(0, os.path.dirname(__file__))
import test_telegram_bridge as bridge  # noqa: E402

REPO_ROOT = Path(os.environ.get("ROB_BOX_REPO_ROOT") or Path(__file__).resolve().parents[3])
CONFIG = REPO_ROOT / "docker" / "sound" / "config" / "telegram_bot" / "telegram_bot.yaml"
CHAT = 42


class BadRequest(Exception):
    """Как ``telegram.error.BadRequest``: обработчик узнаёт её по имени класса."""


class MovePadCase(unittest.IsolatedAsyncioTestCase):
    def setUp(self) -> None:
        self.module = bridge._load_telegram_node_module()
        self.callbacks = importlib.import_module("rob_box_telegram.handlers.callbacks")
        self.velocities = importlib.import_module("rob_box_telegram.keyboard_layouts").MOVE_VELOCITIES
        importlib.import_module("rob_box_telegram.auth")._allowed_users = {CHAT}
        for patcher in (
            patch.object(self.module.TelegramNode, "_start_telegram_bot", lambda node, token: None),
            patch.dict(os.environ, {"TELEGRAM_BOT_TOKEN": "test-token"}),
        ):
            patcher.start()
            self.addCleanup(patcher.stop)

    def make_node(self, **from_yaml):
        """Узел с умолчаниями из кода; ``from_yaml`` — значения, которые rclpy взял бы из файла параметров."""

        def declare_parameter(node, name, default_value=None):
            node._declared_parameters[name] = from_yaml.get(name, default_value)

        with patch.object(self.module.Node, "declare_parameter", declare_parameter):
            node = self.module.TelegramNode()
        node.wheel._wait_s = 0.0  # замков никто не шлёт: ждать нечего
        return node

    @staticmethod
    def lock(node, **raised) -> None:
        """Замки на роботе: ``teleop_lock=True`` — руль у шлема, ``joystick_lock=True`` — включён пульт."""
        node.wheel.look()
        for sub in node._created_subscriptions:
            if sub.topic in ("/teleop_lock", "/joystick_lock"):
                sub.callback(SimpleNamespace(data=raised.get(sub.topic.strip("/"), False)))

    @staticmethod
    def sent(node) -> list:
        """Что ушло в ``/cmd_vel_web``: пары (линейная, угловая)."""
        published = [call.args[0] for call in node.cmd_vel_pub.publish.call_args_list]
        return [(twist.linear.x, twist.angular.z) for twist in published]

    async def press(self, node, direction: str, edit_error=None) -> tuple:
        """Нажать кнопку пульта; вернуть (текст ответа, отложенные вызовы [(пауза, колбэк)])."""
        query = MagicMock(data=f"move:{direction}", answer=AsyncMock())
        query.edit_message_text = AsyncMock(side_effect=edit_error)
        query.message.chat_id = CHAT
        update, context = SimpleNamespace(callback_query=query), SimpleNamespace(bot_data={"node": node})
        timers = []
        with patch.object(asyncio.get_running_loop(), "call_later", lambda *args: timers.append(args)):
            await self.callbacks.callback_handler(update, context)
        reply = query.edit_message_text.call_args
        return (reply.args or [reply.kwargs.get("text")])[0], timers


class TestSpeedLimits(MovePadCase):
    async def test_lower_limit_from_yaml_slows_every_button(self):
        node = self.make_node(max_linear_speed=0.05, max_angular_speed=0.1)
        for direction, (linear, angular) in self.velocities.items():
            with self.subTest(direction):
                await self.press(node, direction)
                sent_linear, sent_angular = self.sent(node)[-1]
                self.assertAlmostEqual(abs(sent_linear), min(abs(linear), 0.05))
                self.assertAlmostEqual(abs(sent_angular), min(abs(angular), 0.1))
                # Предел меняет величину, а не сторону.
                self.assertGreaterEqual(sent_linear * linear, 0.0)
                self.assertGreaterEqual(sent_angular * angular, 0.0)

    async def test_higher_limit_keeps_button_speed(self):
        node = self.make_node(max_linear_speed=5.0, max_angular_speed=5.0)
        for direction, speeds in self.velocities.items():
            with self.subTest(direction):
                await self.press(node, direction)
                self.assertEqual(self.sent(node)[-1], speeds)

    async def test_negative_limit_means_stand_still(self):
        node = self.make_node(max_linear_speed=-0.1, max_angular_speed=-0.1)
        for direction in self.velocities:
            with self.subTest(direction):
                await self.press(node, direction)
                self.assertEqual(self.sent(node)[-1], (0.0, 0.0))

    async def test_reply_shows_the_speed_robot_got(self):
        node = self.make_node(max_linear_speed=0.05)
        text, _ = await self.press(node, "backward")
        self.assertEqual(text, "⬇️ backward (lin=-0.05, ang=0.0)")


class TestStopAfterPress(MovePadCase):
    async def test_stop_follows_after_move_duration(self):
        node = self.make_node(move_duration=0.2)
        _, timers = await self.press(node, "forward")
        self.assertEqual([delay for delay, _ in timers], [0.2])
        self.assertEqual(len(self.sent(node)), 1)
        timers[0][1]()
        self.assertEqual(self.sent(node)[1:], [(0.0, 0.0)])

    async def test_stop_button_sends_zero_at_once(self):
        node = self.make_node()
        text, timers = await self.press(node, "stop")
        self.assertEqual((self.sent(node), timers, text), ([(0.0, 0.0)], [], "⏹ Остановлен"))


class TestWhoHoldsTheWheel(MovePadCase):
    """Замок глушит кнопку на роботе: бот называет того, кто рулит, а не говорит «поехал»."""

    async def test_the_helmet_or_the_remote_drives(self):
        for raised, who in (("teleop_lock", "рулит человек в шлеме"), ("joystick_lock", "рулят с пульта")):
            with self.subTest(raised):
                node = self.make_node()
                self.lock(node, **{raised: True})
                text, timers = await self.press(node, "forward")
                self.assertEqual((self.sent(node), timers), ([], []))
                self.assertIn(who, text)

    async def test_free_wheel_moves_the_robot(self):
        node = self.make_node()
        self.lock(node)
        await self.press(node, "forward")
        self.assertEqual(self.sent(node), [self.velocities["forward"]])

    async def test_stop_goes_out_at_once_and_does_not_claim_what_it_cannot(self):
        """Ноль уходит всегда, но «Остановлен» бот скажет, только если робот его послушал."""
        node = self.make_node()
        self.lock(node, teleop_lock=True)
        text, _ = await self.press(node, "stop")
        self.assertEqual(self.sent(node), [(0.0, 0.0)])
        self.assertIn("рулит человек в шлеме", text)


class TestAvatarCommand(MovePadCase):
    async def ask(self, node) -> str:
        commands = importlib.import_module("rob_box_telegram.handlers.commands")
        message = MagicMock(reply_text=AsyncMock())
        update = SimpleNamespace(effective_chat=SimpleNamespace(id=CHAT), message=message)
        await commands.avatar_handler(update, SimpleNamespace(bot_data={"node": node}))
        return message.reply_text.call_args.args[0]

    async def test_it_names_the_driver(self):
        node = self.make_node()
        self.assertIn("не знаю", await self.ask(node))  # замков не слышно — так и сказано
        self.lock(node)
        self.assertIn("Руль свободен", await self.ask(node))
        self.lock(node, joystick_lock=True)
        self.assertIn("рулят с пульта", await self.ask(node))

    async def test_buttons_of_the_old_card_turn_it_into_the_new_one(self):
        """«Взять руль» осталась в старых чатах. Обещать руль бот больше не может."""
        node = self.make_node()
        self.lock(node, teleop_lock=True)
        for data in ("floor:take:teleop", "floor:release:voice", "avatar:refresh"):
            with self.subTest(data):
                query = MagicMock(data=data, answer=AsyncMock(), edit_message_text=AsyncMock())
                query.message.chat_id = CHAT
                await self.callbacks.callback_handler(
                    SimpleNamespace(callback_query=query), SimpleNamespace(bot_data={"node": node})
                )
                query.answer.assert_awaited_once()
                self.assertIn("рулит человек в шлеме", query.edit_message_text.call_args.kwargs["text"])


class TestRepeatedPress(MovePadCase):
    async def test_same_reply_text_is_not_an_error(self):
        """Второе «вперёд» подряд даёт тот же текст, и Telegram отвечает отказом: команда всё равно ушла."""
        node = self.make_node()
        refusal = BadRequest("Message is not modified: specified new message content and reply markup are the same")
        _, timers = await self.press(node, "forward", edit_error=refusal)
        self.assertEqual(self.sent(node), [self.velocities["forward"]])
        self.assertEqual(len(timers), 1)


class TestConfigFile(MovePadCase):
    def test_every_yaml_parameter_is_declared_with_the_same_type(self):
        """rclpy молча пропускает неизвестный ключ файла, а ключ чужого типа (1 вместо 1.0) роняет узел."""
        declared = self.make_node()._declared_parameters
        parameters = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))["telegram_node"]["ros__parameters"]
        self.assertEqual(sorted(set(parameters) - set(declared)), [], "ключи есть в файле, но узел их не читает")
        wrong = {key: value for key, value in parameters.items() if type(value) is not type(declared[key])}
        self.assertEqual(wrong, {}, "тип значения не тот, с каким узел объявил параметр")


if __name__ == "__main__":
    unittest.main()
