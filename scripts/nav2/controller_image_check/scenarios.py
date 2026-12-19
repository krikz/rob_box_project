"""Scenes, plant and expectations of the controller image check (#5551).

No ROS here: the unit tests import this file on a machine without ROS.
"""

from __future__ import annotations

import math

import numpy

# The body: footprint of the local costmap (nav2_params.yaml), base_footprint.
X_MAX = 0.3064
X_MIN = -0.3036
Y_MAX = 0.3025
Y_MIN = -0.3025
# The band next to the body where the controller counts obstacle cells
# (kBlockGapM in docker/main/nav2/controller_stuck_against.patch).
NEAR_GAP_M = 0.20
WALL_GAP_M = 0.10
FAR_WALL_GAP_M = 0.22
CELL_M = 0.05

# velocity_smoother deadband_velocity (nav2_params.yaml). The chain behind the
# controller zeroes a command under it: the wheels never get it.
DEADBAND_V = 0.02
DEADBAND_W = 0.05
COMMAND_TIMEOUT_S = 0.5

# A body that another input turns back and forth: slower than DWB's own turn,
# wider than the rest threshold of the check.
CREEP_RATE = 0.04
CREEP_AMPLITUDE = 0.08

TURN_IN_PLACE_TEXT = "Failed to make progress: stuck against obstacle, turn in place"
NO_PROGRESS_TEXT = "Failed to make progress"

RAY_ANGLES = -math.pi + numpy.arange(360) * (2.0 * math.pi / 360.0)

ROOM = [
    ((-2.2, -2.2), (3.2, -2.2)),
    ((3.2, -2.2), (3.2, 2.2)),
    ((3.2, 2.2), (-2.2, 2.2)),
    ((-2.2, 2.2), (-2.2, -2.2)),
]
FRONT_WALL = ((X_MAX + WALL_GAP_M, -1.5), (X_MAX + WALL_GAP_M, 1.5))
SIDE_WALL = ((-1.5, Y_MAX + WALL_GAP_M), (3.0, Y_MAX + WALL_GAP_M))
FAR_FRONT_WALL = ((X_MAX + FAR_WALL_GAP_M, -1.5), (X_MAX + FAR_WALL_GAP_M, 1.5))

# The goal is inside the goal window (xy_goal_tolerance 0.25 m) and asks for a
# turn of 1.5 rad: DWB gives no drive command there, only a turn.
TURN_GOAL = (0.05, 0.0, -1.5)

# The check fails progress after kSpinWindowS = 5 s; the stock allowance is
# movement_time_allowance = 30 s. The bounds leave room for a slow emulation.
STALL = {"status": "ABORTED", "min_s": 4.5, "max_s": 9.0, "failure": "turn_in_place"}
ALLOWANCE = {"status": "ABORTED", "min_s": 28.0, "max_s": 34.0, "failure": "allowance"}

SCENARIOS = {
    # A wall a palm ahead of the nose; the body obeys the commands that pass
    # the deadband. HIL 12.12: the robot stood there for 30 s and more.
    "wall_stall": {
        "walls": ROOM + [FRONT_WALL],
        "goal": TURN_GOAL,
        "plant": "deadband",
        "observe_s": 50.0,
        "expect": STALL,
    },
    "side_wall_stall": {
        "walls": ROOM + [SIDE_WALL],
        "goal": TURN_GOAL,
        "plant": "deadband",
        "observe_s": 50.0,
        "expect": STALL,
    },
    # The body answers no command at all: the same body with and without a
    # wall isolates the map condition of the check.
    "held_wall": {
        "walls": ROOM + [FRONT_WALL],
        "goal": TURN_GOAL,
        "plant": "held",
        "observe_s": 50.0,
        "expect": STALL,
    },
    "held_no_wall": {
        "walls": ROOM,
        "goal": TURN_GOAL,
        "plant": "held",
        "observe_s": 50.0,
        "expect": ALLOWANCE,
    },
    # A wall, and a body that keeps turning: not at rest, the check is silent.
    "creep": {
        "walls": ROOM + [FRONT_WALL],
        "goal": TURN_GOAL,
        "plant": "creep",
        "observe_s": 50.0,
        "expect": ALLOWANCE,
    },
    "no_wall": {
        "walls": ROOM,
        "goal": TURN_GOAL,
        "plant": "deadband",
        "observe_s": 40.0,
        "expect": {"status": "SUCCEEDED", "min_s": 0.0, "max_s": 10.0, "failure": None},
    },
    # A wall whose cells lie outside the band: the turn is free.
    "wall_far": {
        "walls": ROOM + [FAR_FRONT_WALL],
        "goal": TURN_GOAL,
        "plant": "deadband",
        "observe_s": 40.0,
        "expect": {"status": "SUCCEEDED", "min_s": 0.0, "max_s": 10.0, "failure": None},
    },
    # A drive along a wall a palm from the side: a drive command is not a turn
    # in place, whatever lies next to the body.
    "along_wall": {
        "walls": ROOM + [SIDE_WALL],
        "goal": (1.2, 0.0, 0.0),
        "plant": "deadband",
        "observe_s": 60.0,
        "expect": {"status": "SUCCEEDED", "min_s": 0.0, "max_s": 25.0, "failure": None},
    },
}


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Body:
    """Kinematic body behind the command chain of the robot."""

    def __init__(self, plant):
        self.plant = plant
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.creep_direction = -1.0

    def velocity(self, command, command_age, goal_active):
        if self.plant == "held":
            return 0.0, 0.0
        if self.plant == "creep":
            if not goal_active:
                return 0.0, 0.0
            if self.yaw <= -CREEP_AMPLITUDE:
                self.creep_direction = 1.0
            elif self.yaw >= CREEP_AMPLITUDE:
                self.creep_direction = -1.0
            return 0.0, self.creep_direction * CREEP_RATE
        if command_age is None or command_age > COMMAND_TIMEOUT_S:
            return 0.0, 0.0
        v, w = command
        if abs(v) < DEADBAND_V:
            v = 0.0
        if abs(w) < DEADBAND_W:
            w = 0.0
        return v, w

    def step(self, dt, command, command_age, goal_active):
        self.v, self.w = self.velocity(command, command_age, goal_active)
        # A standing body reports the very same pose, not one rounded again.
        if self.w != 0.0:
            self.yaw = wrap_angle(self.yaw + self.w * dt)
        if self.v != 0.0:
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt


def cast_rays(walls, x, y, yaw):
    """Ranges of an ideal lidar at the body centre, one ray per degree."""
    angles = RAY_ANGLES + yaw
    direction_x = numpy.cos(angles)
    direction_y = numpy.sin(angles)
    best = numpy.full(angles.shape, numpy.inf)
    for (ax, ay), (bx, by) in walls:
        edge_x = bx - ax
        edge_y = by - ay
        offset_x = ax - x
        offset_y = ay - y
        denominator = direction_x * edge_y - direction_y * edge_x
        with numpy.errstate(divide="ignore", invalid="ignore"):
            distance = (offset_x * edge_y - offset_y * edge_x) / denominator
            along = (offset_x * direction_y - offset_y * direction_x) / denominator
        hit = (
            (numpy.abs(denominator) > 1e-12)
            & (distance > 0.0)
            & (along >= 0.0)
            & (along <= 1.0)
        )
        best = numpy.where(hit & (distance < best), distance, best)
    return best


def near_body_count(centres_x, centres_y, x, y, yaw):
    """Cells outside the body and within NEAR_GAP_M of its outline.

    The same reading as stuckNearBody in the patch: cell centres, body frame.
    """
    dx = numpy.asarray(centres_x, dtype=float) - x
    dy = numpy.asarray(centres_y, dtype=float) - y
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    local_x = dx * cos_yaw + dy * sin_yaw
    local_y = -dx * sin_yaw + dy * cos_yaw
    gap = numpy.hypot(
        local_x - numpy.clip(local_x, X_MIN, X_MAX),
        local_y - numpy.clip(local_y, Y_MIN, Y_MAX),
    )
    return int(numpy.count_nonzero((gap > 0.0) & (gap <= NEAR_GAP_M)))


def scan_cells(walls, x, y, yaw):
    """Centres of the costmap cells the lidar marks from this pose."""
    ranges = cast_rays(walls, x, y, yaw)
    seen = numpy.isfinite(ranges)
    angles = RAY_ANGLES[seen] + yaw
    hit_x = x + ranges[seen] * numpy.cos(angles)
    hit_y = y + ranges[seen] * numpy.sin(angles)
    cells = {
        (math.floor(px / CELL_M), math.floor(py / CELL_M))
        for px, py in zip(hit_x, hit_y)
    }
    centres_x = [(column + 0.5) * CELL_M for column, _ in cells]
    centres_y = [(row + 0.5) * CELL_M for _, row in cells]
    return centres_x, centres_y


def verdict(scenario_name, status, seconds, log_text):
    """Why the run does not match the expectation; an empty list is a pass."""
    expect = SCENARIOS[scenario_name]["expect"]
    reasons = []
    if status != expect["status"]:
        reasons.append(f"status {status}, expected {expect['status']}")
    if seconds is None:
        reasons.append("no result in the observation time")
    elif not expect["min_s"] <= seconds <= expect["max_s"]:
        reasons.append(
            f"result after {seconds:.2f} s, expected {expect['min_s']:g}..{expect['max_s']:g} s"
        )
    failures = [line for line in log_text.splitlines() if NO_PROGRESS_TEXT in line]
    turn_in_place = any(TURN_IN_PLACE_TEXT in line for line in failures)
    if expect["failure"] == "turn_in_place" and not turn_in_place:
        reasons.append("the log has no turn-in-place failure")
    if expect["failure"] == "allowance" and (turn_in_place or not failures):
        reasons.append(
            "the log has no stock progress failure, or has the turn-in-place one"
        )
    if expect["failure"] is None and failures:
        reasons.append("the log has a progress failure")
    return reasons
