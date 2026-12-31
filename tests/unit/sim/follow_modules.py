"""Модули стенда слежения (#6080) вместе с расчётом цели тула ``follow_person`` - из чекаута."""

from __future__ import annotations

from robot_tools import robot_tools

with robot_tools():
    from rob_box_mcp_tools.core import approach, follow, person_look  # noqa: F401
    from rob_box_sim import follow_bench, follow_crowd, follow_scene  # noqa: F401
