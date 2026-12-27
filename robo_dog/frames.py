"""The transform tree, declared once so it can be checked (pure maths, no ROS).

Every sensor reading is only as good as the frame it is attached to. A depth point cloud with the wrong
optical frame still looks like a point cloud; it is just in the wrong place, and nothing downstream will
complain. SLAM on Day 17 and Nav2 on Day 18 both consume this tree, so an error here surfaces much later
as "the map is skewed" rather than as a transform bug.

So the chain from base_link to each sensor is written here as data, matching the URDF, and the tests
derive the sensor mounting heights from it. If someone moves a joint in the URDF without updating
robo_dog/sensing.py, the numbers stop agreeing and a test fails.

Conventions:
  robot frames  x forward, y left, z up
  optical frames (ROS cameras)  z forward, x right, y down - which is a different thing entirely, and
                the reason camera_optical_frame exists at all
"""
import math

# (parent, child, xyz, rpy, joint axis or None if fixed)
# Must match urdf/robo_dog.urdf.xacro.
TREE = [
    ('base_link', 'trunk', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), None),
    ('trunk', 'imu_link', (0.0, 0.0, 0.05), (0.0, 0.0, 0.0), None),
    ('trunk', 'lidar_link', (0.0, 0.0, 0.22), (0.0, 0.0, 0.0), None),
    ('trunk', 'tail', (-0.20, 0.0, 0.05), (0.0, 0.0, 0.0), None),
    ('trunk', 'neck', (0.20, 0.0, 0.05), (0.0, 0.0, 0.0), 'z'),          # neck_pan_joint
    ('neck', 'head', (0.08, 0.0, 0.05), (0.0, 0.0, 0.0), 'y'),           # neck_tilt_joint
    ('head', 'camera_link', (0.145, 0.0, 0.03), (0.0, 0.2618, 0.0), None),
    ('camera_link', 'camera_optical_frame', (0.0, 0.0, 0.0),
     (-math.pi / 2, 0.0, -math.pi / 2), None),
]

# The frame each sensor stamps its messages with, which must exist in the tree above.
SENSOR_FRAMES = {
    'imu': 'imu_link',
    'scan': 'lidar_link',
    'camera': 'camera_optical_frame',
}

ODOM_FRAME = 'odom'
BASE_FRAME = 'base_link'
MAP_FRAME = 'map'          # Day 17: SLAM publishes map -> odom above all of this


def rotation(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), as a 3x3 list of rows."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def axis_rotation(axis, angle):
    return {'x': rotation(angle, 0, 0), 'y': rotation(0, angle, 0),
            'z': rotation(0, 0, angle)}[axis]


def multiply(a, b):
    """Compose two transforms, each (R, t), as a then b: the result maps b's frame into a's parent."""
    ra, ta = a
    rb, tb = b
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    t = tuple(ta[i] + sum(ra[i][k] * tb[k] for k in range(3)) for i in range(3))
    return r, t


def apply(transform, point):
    """Map a point expressed in the child frame into the parent frame."""
    r, t = transform
    return tuple(t[i] + sum(r[i][k] * point[k] for k in range(3)) for i in range(3))


def link_transform(parent, child, joints=None):
    """The single transform from `parent` to `child`, with any joint angle applied.

    joints maps a child link name to that joint's angle, so {'neck': 0.5} pans the head.
    """
    for p, c, xyz, rpy, axis in TREE:
        if (p, c) == (parent, child):
            r = rotation(*rpy)
            if axis is not None:
                r = multiply((r, (0, 0, 0)), (axis_rotation(axis, (joints or {}).get(c, 0.0)),
                                              (0, 0, 0)))[0]
            return r, xyz
    raise KeyError(f'no transform {parent} -> {child}')


def chain(target, joints=None, start=BASE_FRAME):
    """Compose the whole chain from `start` down to `target`."""
    path = []
    node = target
    parents = {c: p for p, c, _, _, _ in TREE}
    while node != start:
        if node not in parents:
            raise KeyError(f'{target} is not connected to {start}')
        path.append((parents[node], node))
        node = parents[node]
    out = ([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], (0.0, 0.0, 0.0))
    for parent, child in reversed(path):
        out = multiply(out, link_transform(parent, child, joints))
    return out


def position_of(frame, joints=None):
    """Where a frame's origin sits in base_link coordinates."""
    return chain(frame, joints)[1]


def children():
    return {c for _, c, _, _, _ in TREE}


def movable_joints():
    return [c for _, c, _, _, axis in TREE if axis is not None]
