"""``get_battery_level``: сколько осталось словами, понятными человеку у робота (#5396).

27.12.2026 робот отвечал бы «заряд 31 %» в ту минуту, когда погасли платы, а сразу после полного разряда, на проводе, -
«88 %». Остаток считается по настоящему разряду (``rob_box_core.battery``), а на проводе его по вольтам не видно.
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.tools.perception import GetBatteryLevelTool


def _answer(volts):
    tool = GetBatteryLevelTool(None)
    tool.update_battery(volts)
    return tool.execute()


@pytest.mark.parametrize(
    "volts, phrase",
    [
        (38.1, "Заряд 57 %: стоя хватит минут на 20."),
        (37.5, "Заряд 15 %: стоя хватит минут на 5, пора на зарядку."),
        (36.5, "Заряд 0 %: стоя хватит минут на 0, пора на зарядку."),
    ],
)
def test_without_the_wire_it_says_how_long_the_robot_will_stand(volts, phrase):
    result = _answer(volts)
    assert result.success and result.message == phrase
    assert result.data["battery_charging"] is False
    assert f"{result.data['battery_level']} %" in phrase


@pytest.mark.parametrize(
    "volts, phrase", [(40.7, "Стою на зарядке, ещё заряжаюсь."), (41.1, "Стою на зарядке, батарея заряжена.")]
)
def test_on_the_wire_there_is_no_percent_to_quote(volts, phrase):
    """Через минуту после полного разряда шина показала 40,7 В: «99 %» было бы неправдой."""
    result = _answer(volts)
    assert result.message == phrase
    assert result.data == {"battery_charging": True, "warning": False}


def test_the_answer_backs_what_the_robot_says_about_the_battery():
    """Ядро пропускает слова о заряде, только если в данных тула есть такой ключ - и на проводе тоже."""
    from rob_box_dialog import knowledge as kn

    keys = kn.STATE_CLAIMS["battery"].keys
    for volts in (38.0, 41.0):
        assert any(key in name for name in _answer(volts).data for key in keys)


@pytest.mark.parametrize("volts", [None, 0.0, float("nan")])
def test_no_data_is_said_as_such(volts):
    result = _answer(volts)
    assert not result.success and "недоступны" in result.error
