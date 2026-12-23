"""Speedflips for the kickoff: one per spot, found by a search in the simulator for the soonest arrival at the ball.

Each lands on four flat wheels with the nose along the direction of travel, so that the chain starts at once. Boost is
only used for the flip itself.
"""
from math import cos, hypot, sin

from .planner import Ctl

HOP, HELD = 2, 3       # jump values, see pilot.py
# spot; ticks: jump at, steer for, jump held, dodge after the jump, dodge held, first half of the turn until;
# then steer, dodge angle, yaw and roll in the first half, pitch, yaw and roll in the second
FLIPS = (
    ((2048, 2560), (20, 21, 3, 10, 3, 40, -0.42, 0.695, -0.641, 0.483, 0.942, 0.318, 0.92)),
    ((256, 3840), (21, 30, 7, 9, 4, 47, -0.882, 0.792, -0.522, 0.493, 0.863, 0.621, 1.0)),
    ((0, 4608), (8, 31, 8, 10, 3, 33, -0.811, 0.58, -0.944, 0.92, 0.858, 0.344, 0.973)),
)
FLIPS_V3 = (        # searched again for DashSave V3.1 with the small pads and the boost after the landing (ds3 tf/flipsearch.py)
    ((2048, 2560), (28, 32, 8, 9, 4, 46, -0.52, 0.649, -0.655, 1, 0.788, -0.214, 1)),
    ((256, 3840), (24, 26, 8, 9, 4, 53, -0.892, 0.693, -0.918, 1, 0.742, 0.178, 0.967)),
    ((0, 4608), (25, 25, 9, 10, 1, 37, -0.731, 0.694, 0.014, 0.957, 0.847, 0.415, 0.929)),
)
NEW_FLIPS = 0          # 1: FLIPS_V3; 0: the flips of DashStriker V3
LENGTH = 160


def speedflip(pos, side: int) -> list[Ctl] | None:
    """The flip for the kickoff spot the car is on, or None if it is on none of them. `side`: +1 when attacking +y."""
    for (x, y), move in (FLIPS_V3 if NEW_FLIPS else FLIPS):
        if hypot(abs(pos[0]) - x, abs(pos[1]) - y) < 60 and pos[1] * side < 0:
            mirror = 1 if pos[0] * side <= 0 else -1          # they were searched from the spots at -x, -y
            return controls(move, mirror)
    return None


def controls(move, mirror: int) -> list[Ctl]:
    at, steer_for, held, gap, dodge_held, half, steer, angle, yaw1, roll1, pitch2, yaw2, roll2 = move
    out = []
    for t in range(LENGTH):
        c = Ctl(throttle=1.0, boost=1)
        k = t - at
        m = k - gap
        if t < steer_for:
            c.steer = steer * mirror
        if 0 <= k < held:
            c.jump = HOP if k == 0 else HELD
        if 0 <= m <= dodge_held:
            c.pitch, c.yaw, c.jump = -cos(angle), sin(angle) * mirror, int(m == 0)
        elif dodge_held < m <= half:
            c.pitch, c.yaw, c.roll = 1.0, yaw1 * mirror, roll1 * mirror
        elif m > half:
            c.pitch, c.yaw, c.roll = pitch2, yaw2 * mirror, roll2 * mirror
        out.append(c)
    return out
