#!/usr/bin/env python3
"""Tests for rob_box_telegram.keyboard_layouts module."""

import unittest

from telegram import InlineKeyboardMarkup

from rob_box_telegram import keyboard_layouts
from rob_box_telegram.keyboard_layouts import (
    MAIN_MENU_KEYBOARD,
    MOVE_VELOCITIES,
    MOVEMENT_KEYBOARD,
)


class TestMovementVelocities(unittest.TestCase):
    """Tests for movement velocity presets."""

    def test_all_directions_defined(self):
        expected = {
            "forward", "backward", "left", "right",
            "forward_left", "forward_right",
            "backward_left", "backward_right",
            "stop",
        }
        self.assertEqual(set(MOVE_VELOCITIES.keys()), expected)

    def test_stop_is_zero(self):
        self.assertEqual(MOVE_VELOCITIES["stop"], (0.0, 0.0))

    def test_forward_positive_linear(self):
        self.assertGreater(MOVE_VELOCITIES["forward"][0], 0)
        self.assertEqual(MOVE_VELOCITIES["forward"][1], 0)

    def test_backward_negative_linear(self):
        self.assertLess(MOVE_VELOCITIES["backward"][0], 0)

    def test_left_positive_angular(self):
        self.assertGreater(MOVE_VELOCITIES["left"][1], 0)

    def test_right_negative_angular(self):
        self.assertLess(MOVE_VELOCITIES["right"][1], 0)

    def test_safe_speeds(self):
        """All velocities should be within safety limits."""
        for direction, (lin, ang) in MOVE_VELOCITIES.items():
            self.assertLessEqual(abs(lin), 0.3, f"{direction} linear too fast: {lin}")
            self.assertLessEqual(abs(ang), 0.5, f"{direction} angular too fast: {ang}")


class TestKeyboardStructure(unittest.TestCase):
    """Tests for keyboard markup structure."""

    def test_movement_keyboard_has_buttons(self):
        rows = MOVEMENT_KEYBOARD.inline_keyboard
        self.assertGreater(len(rows), 0)
        # Check all callback_data starts with expected prefix
        for row in rows:
            for btn in row:
                self.assertTrue(
                    btn.callback_data.startswith("move:") or btn.callback_data.startswith("quick:"),
                    f"Unexpected callback_data: {btn.callback_data}",
                )

    def test_main_menu_has_buttons(self):
        rows = MAIN_MENU_KEYBOARD.inline_keyboard
        self.assertGreater(len(rows), 0)

    def test_arrow_points_where_the_robot_goes(self):
        """По вертикали стрелка — знак линейной скорости, по горизонтали — знак угловой (влево = плюс)."""
        arrows = {
            "⬆": (1, 0), "⬇": (-1, 0), "⬅": (0, 1), "➡": (0, -1),
            "↖": (1, 1), "↗": (1, -1), "↙": (-1, 1), "↘": (-1, -1),
        }
        captions = {button.callback_data: button.text for row in MOVEMENT_KEYBOARD.inline_keyboard for button in row}
        for direction, speeds in MOVE_VELOCITIES.items():
            if direction == "stop":
                continue
            with self.subTest(direction):
                signs = tuple((speed > 0) - (speed < 0) for speed in speeds)
                self.assertEqual(arrows[captions[f"move:{direction}"][0]], signs)

    def test_captions_have_no_broken_characters(self):
        """«Глубина» и «Статус» с марта показывали U+FFFD вместо значка."""
        keyboards = {name: value for name, value in vars(keyboard_layouts).items()
                     if isinstance(value, InlineKeyboardMarkup)}
        self.assertIn("MAIN_MENU_KEYBOARD", keyboards)
        broken = [(name, button.text) for name, keyboard in keyboards.items()
                  for row in keyboard.inline_keyboard for button in row if "\ufffd" in button.text]
        self.assertEqual(broken, [])


if __name__ == "__main__":
    unittest.main()
