"""Velocity-driven trot (pure maths, no ROS): turn a body velocity command into foot paths.

A command is (vx, vy, wz): forward speed (m/s), sideways speed (m/s), turn rate (rad/s, positive = left).

While a foot is on the ground it must move BACKWARD relative to the body at the speed the ground moves
under the body. A leg at body position (x, y) sees the ground moving at -(v + w x r), with
    w x r = (-wz*y, wz*x)
so during the stance phase (duty * T seconds) the foot travels back by
    Sx = (vx - wz*y) * duty * T      Sy = (vy + wz*x) * duty * T
Legs on the outside of a turn travel further than legs on the inside, which is what turns the dog.

Day 5's foot path is linear in the step length, so the path for a step of (Sx, Sy) is that of a unit step
scaled by Sx in x and by Sy in y; the lift is shared. This reproduces the Day 7 trot exactly when
vy = wz = 0 and the step is the same.
"""
from robo_dog.body import body_pose_joints, hip_position
from robo_dog.gait import foot_offset
from robo_dog.kinematics import HIP_OUT, LEGS, SIDE
from robo_dog.trot import DUTY, LEG_OFFSETS

CYCLE_TIME = 1.2   # s, the best cycle from the Day 7 sweep
STEP_HEIGHT = 0.04  # m
S_MAX = 0.08        # m, longest allowed foot travel in stance (joint limits were checked up to this)


def leg_xy(leg):
    """Nominal foot position (x, y) in the trunk frame (under the hip, offset outward)."""
    hx, hy, _ = hip_position(leg)
    return hx, hy + SIDE[leg] * HIP_OUT


def foot_steps(vx, vy, wz, cycle_time=CYCLE_TIME, duty=DUTY):
    """Stance travel (Sx, Sy) in metres for every leg."""
    out = {}
    for leg in LEGS:
        x, y = leg_xy(leg)
        out[leg] = ((vx - wz * y) * duty * cycle_time, (vy + wz * x) * duty * cycle_time)
    return out


def limit_command(vx, vy, wz, cycle_time=CYCLE_TIME, s_max=S_MAX):
    """Scale (vx, vy, wz) down together so no foot travels more than s_max. Direction is kept."""
    worst = max(max(abs(sx), abs(sy)) for sx, sy in foot_steps(vx, vy, wz, cycle_time).values())
    if worst <= s_max:
        return vx, vy, wz
    k = s_max / worst
    return vx * k, vy * k, wz * k


def rate_limit(current, target, max_delta):
    """Move `current` toward `target` by at most `max_delta`."""
    d = target - current
    if abs(d) <= max_delta:
        return target
    return current + max_delta * (1.0 if d > 0 else -1.0)


def foot_offsets(phase, steps, lift, step_height=STEP_HEIGHT):
    out = {}
    for leg in LEGS:
        ux, dz = foot_offset((phase - LEG_OFFSETS[leg]) % 1.0, 1.0, step_height, DUTY)
        sx, sy = steps[leg]
        out[leg] = (ux * sx, ux * sy, dz * lift)
    return out


def walk_joints(phase, steps, lift, height=0.26, step_height=STEP_HEIGHT, roll=0.0, pitch=0.0):
    """12 joint angles at gait phase `phase` for the given stance travels and lift (0 to 1).

    roll and pitch are a commanded body tilt, which Day 11's balance loop uses to push a tilted body
    back towards level. They default to zero, which is the open-loop gait of Day 8.
    """
    return body_pose_joints(roll=roll, pitch=pitch, height=height,
                            foot_offsets=foot_offsets(phase, steps, lift, step_height))
