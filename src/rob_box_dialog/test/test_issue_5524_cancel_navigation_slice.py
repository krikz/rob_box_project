"""«Отмени навигацию» открывает группу навигации: модель видит ``stop_navigation`` (rob_box_project#5524).

Стенд HIL 12.12.2026, проверка ``stop_active``: цель Nav2 отправил скрипт, робот ехал (проба: ``MUX v=+0.150``). На
«Робот, отмени навигацию.» срез хода был ``tools(10)`` без навигации - слово «навигация» группу ``navigation`` не
открывало. Модель ответила «Отменить навигацию у меня нет такой команды: я не в пути, моторы стоят», робот ехал дальше.

Стоп-слова («стоп», «стой», «остановись») сюда не относятся: их берёт Tier-1 ``stop_all``, движение гасит код.
Третья фраза проверки - «вызови тул stop_navigation» - не речь человека, группу она не открывает и не должна.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for, motion_named, motion_refusal

#: Реплики сеанса дословно, как их отдал STT (00:42:22Z и 00:42:57Z).
HEARD = ["Робот, отмени навигацию.", "Робот, отмени текущую цель навигации."]
#: То же словом о том, что группа делает, и другими глаголами отмены.
SAID = ["Робот, отмени поездку.", "отмена поездки", "прекрати навигацию", "выключи навигацию"]


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0)


def _names(text):
    return {t.name for t in available_tools(_snap(), text=text)}


@pytest.mark.parametrize("text", HEARD + SAID)
def test_cancel_phrase_shows_stop_navigation(text):
    assert "navigation" in groups_for(_snap(), text)
    assert "stop_navigation" in _names(text)


@pytest.mark.parametrize("text", HEARD + SAID)
def test_cancel_phrase_does_not_open_motion_tools(text):
    """Отмена - не просьба ехать: тулы движения по-прежнему открывает только глагол движения (#3779)."""
    assert not motion_named(text)
    assert not set(kn.MOTION_TOOLS) & _names(text)
    assert motion_refusal("navigate_to_waypoint", text)
    assert motion_refusal("stop_navigation", text) is None


def test_tool_name_said_aloud_is_not_a_request():
    assert "navigation" not in groups_for(_snap(), "Робот, вызови тул stop_navigation.")
