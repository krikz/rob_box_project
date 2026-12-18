"""Темп стенда HIL для сроков поездок (``rob_box_mcp_tools.hil_pace``): ``/hil/state`` (#6186), ``rtf`` → срок / rtf."""

import json

import pytest

from rob_box_mcp_tools import hil_pace as hp


class _Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _state(on=True, rtf=0.89):
    data = {"v": 1, "on": on, "world": "building_recess", "since": 1797562271.4}
    if rtf is not None:
        data["rtf"] = rtf
    return json.dumps(data)


@pytest.mark.unit
def test_fresh_stand_state_stretches_the_deadline():
    clock = _Clock()
    pace = hp.HilPace(clock)
    assert pace.factor() == 1.0, "стенда нет - срок как в бою"
    pace.on_message(_state(rtf=0.8))
    assert pace.factor() == pytest.approx(1.25)
    clock.t += hp.FRESH_S + 0.1
    assert pace.factor() == 1.0, "издатель замолчал - стенда нет"


@pytest.mark.unit
@pytest.mark.parametrize("rtf, factor", [(1.3, 1.0), (0.05, 1.0 / hp.RTF_MIN), (0.5, 2.0)])
def test_factor_is_clamped(rtf, factor):
    pace = hp.HilPace(_Clock())
    pace.on_message(_state(rtf=rtf))
    assert pace.factor() == pytest.approx(factor)


@pytest.mark.unit
@pytest.mark.parametrize(
    "raw", [_state(rtf=None), "{}", "not json", json.dumps({"v": 2, "on": True, "rtf": 0.5}), None],
)
def test_without_a_usable_rtf_nothing_changes(raw):
    pace = hp.HilPace(_Clock())
    pace.on_message(raw)
    assert pace.factor() == 1.0


@pytest.mark.unit
def test_stand_off_message_resets_at_once():
    pace = hp.HilPace(_Clock())
    pace.on_message(_state(rtf=0.5))
    pace.on_message(_state(on=False, rtf=None))
    assert pace.factor() == 1.0


@pytest.mark.unit
def test_relay_payload_is_understood():
    """Сообщение издателя (``rob_box_sim.clock_relay.state_payload``) - тот же разбор."""
    assert hp.parse_rtf('{"v": 1, "on": true, "world": "building_recess", "since": 1.0, "rtf": 0.89}') == (True, 0.89)
    assert hp.parse_rtf('{"v": 1, "on": false}') == (False, None)
