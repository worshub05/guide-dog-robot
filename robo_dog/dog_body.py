"""Where the dog's mass actually is (pure maths, no ROS).

Day 6 computed the crawl's stability margin from the TRUNK CENTRE, on the assumption that the centre of
mass sits there. It does not. At the neutral stand the thighs lean backward and the calves come forward,
so each leg's mass ends up behind its hip, and the whole dog is rear-biased. Measured here:
22.1 mm behind the trunk centre, which turns Day 6's claimed 16.2 mm margin into a real 3.1 mm.

Giving the dog a head, neck and muzzle moves the centre of mass forward by 26 mm, to 3.9 mm in front of
the trunk centre, and the margin back up to 13.9 mm. The head is not decoration: it is ballast that
happens to be shaped like a head.

Every number here must match the xacro properties in urdf/robo_dog.urdf.xacro. A test checks the total.
"""
import math

from robo_dog.body import hip_position
from robo_dog.kinematics import HIP_OUT, L1, L2, LEGS, SIDE, stand_pose

# --- masses, matching the URDF (kg) ---
TRUNK_M = 4.30     # reduced from 6.0 so head (1.39 kg) and sensors (0.31 kg) keep the total unchanged
HIP_M = 0.5
THIGH_M = 0.8
CALF_M = 0.3

# --- the dog-shaped parts: (name, mass, position in the trunk frame) ---
HEAD_PARTS = [
    ('neck', 0.40, (0.23, 0.000, 0.07)),
    ('head', 0.70, (0.31, 0.000, 0.13)),
    ('muzzle', 0.10, (0.38, 0.000, 0.11)),
    ('ear_left', 0.02, (0.29, 0.045, 0.17)),    # lowered to clear the LiDAR's scan plane
    ('ear_right', 0.02, (0.29, -0.045, 0.17)),
    ('tail', 0.15, (-0.24, 0.000, 0.08)),
]

# --- Day 14 sensors. The camera goes on the HEAD because looking around is the point of a neck.
# The LiDAR goes on the TRUNK because SLAM wants a sensor frame that does not swing when the dog
# glances sideways, and because the trunk centre is where mass costs the stability margin nothing.
SENSOR_PARTS = [
    ('depth_camera', 0.06, (0.425, 0.000, 0.13)),   # at the muzzle tip: it was seeing its own snout
    ('lidar', 0.25, (0.000, 0.000, 0.22)),         # on a mast: it was seeing its own neck
]

TOTAL_MASS = 12.40           # kg, unchanged from Day 1
COM_OFFSET_X = 0.0060        # m, centre of mass ahead of the trunk centre at the neutral stand
COM_OFFSET_X_NO_SENSORS = 0.0039  # m, the Day 13 figure, before the camera went on the head
COM_OFFSET_X_NO_HEAD = -0.0221   # m, what it was before the head was added (behind the centre)


def leg_parts(height=0.26):
    """(mass, (x, y, z)) for all twelve leg links at the neutral stand, in the trunk frame."""
    angles = stand_pose(height)
    parts = []
    for i, leg in enumerate(LEGS):
        q0, q1, q2 = angles[3 * i:3 * i + 3]
        hx, hy, hz = hip_position(leg)
        s = SIDE[leg]
        parts.append((HIP_M, (hx, hy + s * HIP_OUT / 2, hz)))

        tx, ty, tz = hx, hy + s * HIP_OUT, hz          # thigh joint, in the trunk frame

        def to_trunk(x_leg, z_leg):
            """A point in the leg's own plane, rotated by the hip angle and placed in the trunk frame."""
            return (tx + x_leg, ty - math.sin(q0) * z_leg, tz + math.cos(q0) * z_leg)

        knee = (-L1 * math.sin(q1), -L1 * math.cos(q1))
        foot = (knee[0] - L2 * math.sin(q1 + q2), knee[1] - L2 * math.cos(q1 + q2))
        parts.append((THIGH_M, to_trunk(knee[0] / 2, knee[1] / 2)))
        parts.append((CALF_M, to_trunk((knee[0] + foot[0]) / 2, (knee[1] + foot[1]) / 2)))
    return parts


def all_parts(height=0.26, with_head=True, with_sensors=True):
    if not with_head:
        trunk = 6.0                      # the Day 1 dog, for comparison
    elif not with_sensors:
        trunk = 4.61                     # the Day 13 dog
    else:
        trunk = TRUNK_M                  # the Day 14 dog
    parts = [(trunk, (0.0, 0.0, 0.0))] + leg_parts(height)
    if with_head:
        parts += [(m, p) for _, m, p in HEAD_PARTS]
    if with_head and with_sensors:
        parts += [(m, p) for _, m, p in SENSOR_PARTS]
    return parts


def centre_of_mass(height=0.26, with_head=True, with_sensors=True):
    """(total mass, (x, y, z)) in the trunk frame."""
    parts = all_parts(height, with_head, with_sensors)
    total = sum(m for m, _ in parts)
    return total, tuple(sum(m * p[i] for m, p in parts) / total for i in range(3))
