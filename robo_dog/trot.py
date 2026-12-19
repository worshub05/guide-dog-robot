"""Trot gait (pure maths, no ROS): diagonal leg pairs move together.

Pair A = FL + RR, pair B = FR + RL. Pair B runs half a cycle behind pair A.
With duty 0.65 each pair is on the ground 65% of the time and in the air 35%. Twice per cycle all four
feet are down for 15% of the cycle, and for the other 70% the dog stands on ONE diagonal pair only.

Why this is different from the crawl: two diagonal feet touch the ground along a single line, and the
centre of mass sits right above that line. No body shift can put it inside a support polygon, so the
trot is not statically stable. The dog must get through each two-foot phase quickly, before it has time
to tip about the diagonal. `roll_estimate` models that tipping so we can check it before the simulator.
"""
import math

from robo_dog.body import body_pose_joints
from robo_dog.gait import foot_offset
from robo_dog.kinematics import LEGS

DUTY = 0.65
LEG_OFFSETS = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}
LIFT_THRESHOLD = 0.002

# rough body numbers used by the tipping model (from the URDF): total mass and trunk-centre height
MASS = 12.4
COM_HEIGHT = 0.28      # centre of mass above the ground (m)
ROLL_INERTIA_K = 0.05  # radius of gyration about the body's own axis (m), a rough guess
COM_ERROR = 0.006      # assumed sideways error of the centre of mass from the diagonal line (m)


def leg_phase(leg, t):
    return (t - LEG_OFFSETS[leg]) % 1.0


def foot_offsets(t, step_length, step_height, ramp=1.0):
    out = {}
    for leg in LEGS:
        dx, dz = foot_offset(leg_phase(leg, t), step_length, step_height, DUTY)
        out[leg] = (dx * ramp, 0.0, dz * ramp)
    return out


def trot_joints(t, step_length, step_height, height=0.26, ramp=1.0):
    """The 12 joint angles (order of JOINT_ORDER) at global phase t."""
    return body_pose_joints(height=height, foot_offsets=foot_offsets(t, step_length, step_height, ramp))


def feet_down(t, step_length, step_height, ramp=1.0):
    return [leg for leg, (_, _, dz) in foot_offsets(t, step_length, step_height, ramp).items()
            if dz < LIFT_THRESHOLD]


def roll_estimate(cycle_time, com_error=COM_ERROR):
    """Tilt (rad) the body gains about the diagonal during one two-foot phase.

    Model: a rigid body pivoting on the diagonal line, with the centre of mass a distance `com_error`
    to one side. Gravity torque m*g*e, inertia I = m*(h^2 + k^2) about the line, so
        angular acceleration = g*e / (h^2 + k^2),   tilt = 0.5 * acc * T2^2
    where T2 is the duration of one two-foot phase. It is a rough estimate that ignores the
    controller's stiffness, so the real tilt is smaller; it shows how the risk scales with cycle time.
    """
    # a pair swings for (1 - DUTY) of the cycle; the other pair is the only one on the ground then
    # unless the swings overlap, which they do not for DUTY >= 0.5
    t2 = (1.0 - DUTY) * cycle_time
    acc = 9.81 * com_error / (COM_HEIGHT ** 2 + ROLL_INERTIA_K ** 2)
    return 0.5 * acc * t2 ** 2
