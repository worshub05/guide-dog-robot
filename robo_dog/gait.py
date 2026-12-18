"""Foot trajectories for walking (pure maths, no ROS).

One foot goes round a cycle described by a phase p in [0, 1):

    stance  p in [0, duty)     foot on the ground, moving BACKWARD relative to the body at a
                               constant speed. This is what pushes the body forward.
    swing   p in [duty, 1)     foot in the air, moving FORWARD to the next landing spot.

Everything is relative to the nominal foot position (dx forward, dz up).

    step_length  L   total distance the foot travels back during stance (m)
    step_height  h   how high the foot lifts at the middle of the swing (m)
    duty             fraction of the cycle spent on the ground (0.75 = crawl, 0.5 = trot)

Smoothness choices (so the legs do not jerk or scuff the ground):
  * Vertical: z = h * sin^2(pi*s). It starts and ends at 0 with zero vertical speed, so the foot
    leaves and lands gently.
  * Horizontal swing: a cubic Hermite curve from -L/2 to +L/2 whose speed at both ends equals the
    stance speed. At lift-off and touch-down the foot therefore has the same speed relative to the
    body as in stance: no jump in velocity, and (when the body moves forward at L/(duty*T)) the foot
    is not moving relative to the GROUND when it lands.
"""
import math

from robo_dog.kinematics import HIP_OUT, SIDE, leg_ik_3d


def _check(step_length, step_height, duty):
    if not 0.0 < duty < 1.0:
        raise ValueError(f'duty must be between 0 and 1, got {duty}')
    if step_length < 0 or step_height < 0:
        raise ValueError('step_length and step_height must be >= 0')


def foot_offset(phase, step_length, step_height, duty):
    """Foot offset (dx, dz) from its nominal position at the given phase."""
    _check(step_length, step_height, duty)
    p = phase % 1.0
    half = step_length / 2.0
    if p < duty:                                   # stance: straight line, front to back
        s = p / duty
        return half - step_length * s, 0.0

    s = (p - duty) / (1.0 - duty)                  # swing: back to front, lifted
    m = -step_length * (1.0 - duty) / duty         # dx/ds at both ends = stance speed
    h00 = 2 * s ** 3 - 3 * s ** 2 + 1
    h10 = s ** 3 - 2 * s ** 2 + s
    h01 = -2 * s ** 3 + 3 * s ** 2
    h11 = s ** 3 - s ** 2
    dx = h00 * (-half) + h10 * m + h01 * half + h11 * m
    dz = step_height * math.sin(math.pi * s) ** 2
    return dx, dz


def leg_joints_at(leg, phase, step_length, step_height, duty,
                  height=0.26, width=0.0, x_offset=0.0):
    """Joint angles (hip, thigh, calf) for one leg at a given phase of its cycle."""
    dx, dz = foot_offset(phase, step_length, step_height, duty)
    side = SIDE[leg]
    return leg_ik_3d(x_offset + dx, side * (HIP_OUT + width), -height + dz, side)


def body_speed(step_length, duty, cycle_time):
    """Forward speed (m/s) at which a foot is stationary on the ground during stance."""
    return step_length / (duty * cycle_time)
