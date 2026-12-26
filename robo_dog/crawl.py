"""Crawl gait (pure maths, no ROS): one foot swings at a time, the body sways over the other three.

Duty 0.75 means each foot is in the air for a quarter of the cycle, and the quarters do not overlap,
so three feet are always on the ground. The swing order is RR, FR, RL, FL (a "lateral sequence":
hind foot first, then the front foot on the same side, then the other side).

Why the body must sway: with the body centred, the centre of mass sits exactly on the line between
the two feet that stay diagonal to the lifted one, so the support margin is about zero and the dog
would tip. Before and during each swing the body shifts AWAY from the lifting foot, toward the
triangle formed by the three planted feet.

Everything here is a function of the global phase t in [0, 1) and a `ramp` in [0, 1] that scales all
motion (ramp 0 = the neutral stand, ramp 1 = the full gait). A ramp is used to start and stop smoothly.
"""
import math

from robo_dog.body import body_pose_joints, nominal_feet
from robo_dog.dog_body import COM_OFFSET_X
from robo_dog.gait import foot_offset
from robo_dog.kinematics import LEGS

DUTY = 0.75
LEG_OFFSETS = {'FL': 0.0, 'RR': 0.25, 'FR': 0.5, 'RL': 0.75}  # swing order: RR, FR, RL, FL
LIFT_THRESHOLD = 0.002  # a foot higher than this (m) is "in the air": it no longer supports the body
SWAY_LEAD = 0.125       # sway starts this much of a cycle before a leg lifts...
SWAY_WINDOW = 0.5       # ...and lasts this long (swing is 0.25 long, so sway ends after landing)
DEFAULT_GAIN = 0.35     # body shift = gain * (position of the lifting foot), away from it


def leg_phase(leg, t):
    """Phase of one leg's own cycle when the global phase is t."""
    return (t - LEG_OFFSETS[leg]) % 1.0


def _sway_weight(phase):
    """Smooth 0 -> 1 -> 0 bump, centred on the middle of this leg's swing."""
    u = ((phase - (DUTY - SWAY_LEAD)) % 1.0) / SWAY_WINDOW
    return math.sin(math.pi * u) ** 2 if u < 1.0 else 0.0


def sway_shift(t, height=0.26, gain=DEFAULT_GAIN, ramp=1.0):
    """Trunk shift (sx, sy) in metres: away from every foot that is about to swing or swinging."""
    nominal = nominal_feet(height)
    sx = sy = 0.0
    for leg in LEGS:
        w = _sway_weight(leg_phase(leg, t))
        sx -= gain * w * nominal[leg][0]
        sy -= gain * w * nominal[leg][1]
    return sx * ramp, sy * ramp


def foot_offsets(t, step_length, step_height, ramp=1.0):
    """Foot offsets (dx, 0, dz) for all four legs at global phase t."""
    out = {}
    for leg in LEGS:
        dx, dz = foot_offset(leg_phase(leg, t), step_length, step_height, DUTY)
        out[leg] = (dx * ramp, 0.0, dz * ramp)
    return out


def crawl_joints(t, step_length, step_height, height=0.26, gain=DEFAULT_GAIN, ramp=1.0):
    """The 12 joint angles (order of JOINT_ORDER) at global phase t."""
    sx, sy = sway_shift(t, height, gain, ramp)
    return body_pose_joints(dx=sx, dy=sy, height=height,
                            foot_offsets=foot_offsets(t, step_length, step_height, ramp))


# ---- support polygon and stability margin ----

def _convex_hull(points):
    """Convex hull, counter-clockwise (monotone chain). Fewer than 3 distinct points: returned as is."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def margin_to_polygon(point, support_points):
    """Smallest distance (m) from `point` to an edge of the support polygon.

    Positive = inside (stable). Negative or zero = on the edge or outside (tips over).
    With fewer than 3 support points there is no polygon: returns -1.0.
    """
    hull = _convex_hull(support_points)
    if len(hull) < 3:
        return -1.0
    worst = float('inf')
    for i, a in enumerate(hull):
        b = hull[(i + 1) % len(hull)]
        edge = math.hypot(b[0] - a[0], b[1] - a[1])
        inside = ((b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0])) / edge
        worst = min(worst, inside)
    return worst


def stability_margin(t, step_length, step_height, height=0.26, gain=DEFAULT_GAIN, ramp=1.0,
                     com_x=COM_OFFSET_X, com_y=0.0):
    """Static stability margin (m) at phase t: how far the CENTRE OF MASS is inside the support polygon.

    Day 6 used the trunk centre here, which assumed the centre of mass sits there. It does not: see
    dog_body.py. The real offset is a few millimetres and it decides whether the margin is 14 mm or 3 mm,
    so it is a parameter now rather than an assumption, defaulting to the measured value.

    Support feet are the ones on the ground. Positive means the dog would not tip if it froze right now.
    """
    nominal = nominal_feet(height)
    offsets = foot_offsets(t, step_length, step_height, ramp)
    support = [(nominal[leg][0] + offsets[leg][0], nominal[leg][1])
               for leg in LEGS if offsets[leg][2] < LIFT_THRESHOLD]
    sx, sy = sway_shift(t, height, gain, ramp)
    return margin_to_polygon((sx + com_x, sy + com_y), support)
