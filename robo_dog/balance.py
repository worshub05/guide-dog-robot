"""Balance and heading feedback (pure maths, no ROS).

Everything up to Day 10 was open loop: the dog was told what to do and never looked at what happened.
Day 11 closes two loops using the IMU.

1. ATTITUDE. The IMU measures the trunk's real roll and pitch, which should both be zero while walking on
   flat ground. The correction is a commanded body tilt fed back into the same body-pose control of Day 4.

   Sign, checked against the geometry: a commanded roll of +0.10 rad LENGTHENS the left legs (FL and RL go
   from 0.2668 m to 0.2727 m) and shortens the right ones. Positive roll puts the left side up and the right
   side down, so a body that has really rolled by +e needs its RIGHT legs extended to push that side back up,
   which is a commanded roll of -e. Hence the correction is the NEGATIVE of the measured angle.

   The derivative term uses the gyro directly rather than differentiating the angle, so there is no
   numerical noise: correction = -(kp * angle + kd * angular_rate).

2. HEADING. Yaw is dead reckoning and drifts, so there is no absolute heading to hold. What the dog CAN do
   is hold the heading it had when it was last told to go straight: the yaw error against that reference
   becomes a small turn-rate correction added to the commanded one. This fixes a dog that walks straight
   but gradually veers; it cannot fix the drift of the yaw estimate itself, which needs SLAM (Day 17).

The gains below are starting points chosen for a stable response in a crude model of the body. Day 12 tunes
them against the simulator, which is the only honest way to set them.
"""
import math

# Attitude loop
KP_ATT = 0.8        # commanded tilt per radian of measured tilt
KD_ATT = 0.25       # commanded tilt per rad/s of measured tilt rate
ATT_LIMIT = 0.12    # rad, the most the body may be commanded to counter-tilt (about 7 degrees)
ATT_RATE = 1.5      # rad/s, the fastest that commanded tilt may change

# Heading loop
KP_YAW = 2.4        # rad/s of turn correction per radian of heading error
YAW_LIMIT = 0.25    # rad/s, the most correction the heading loop may ask for
YAW_DEADBAND = 0.02  # rad, errors under about 1 degree are ignored


def clamp(v, limit):
    return max(-limit, min(limit, v))


def wrap_angle(a):
    """Fold an angle into [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def attitude_correction(roll, pitch, wx=0.0, wy=0.0, kp=KP_ATT, kd=KD_ATT, limit=ATT_LIMIT):
    """Commanded (roll, pitch) that pushes a tilted body back towards level.

    roll, pitch: measured angles (rad). wx, wy: measured angular rates about x and y (rad/s).
    The result is the negative of the measured state, clamped, as explained in the module docstring.
    """
    return (clamp(-(kp * roll + kd * wx), limit),
            clamp(-(kp * pitch + kd * wy), limit))


def heading_correction(heading_error, kp=KP_YAW, limit=YAW_LIMIT, deadband=YAW_DEADBAND):
    """Turn-rate correction (rad/s) that steers the dog back onto its reference heading.

    heading_error is reference minus measured yaw, in radians, in any range: it is wrapped here.
    """
    e = wrap_angle(heading_error)
    if abs(e) < deadband:
        return 0.0
    return clamp(kp * e, limit)


def rate_limit(current, target, max_delta):
    """Move `current` towards `target` by at most `max_delta` (same helper as the walk node uses)."""
    d = target - current
    if abs(d) <= max_delta:
        return target
    return current + max_delta * (1.0 if d > 0 else -1.0)
