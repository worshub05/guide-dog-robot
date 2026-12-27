import math

import pytest

from robo_dog.frames import (BASE_FRAME, SENSOR_FRAMES, TREE, apply, chain, children,
                             link_transform, movable_joints, position_of)
from robo_dog.sensing import (CAMERA_MOUNT_X, CAMERA_MOUNT_Z, CAMERA_TILT, LIDAR_MOUNT_Z,
                              TRUNK_HEIGHT, camera_height, lidar_height)


def test_the_tree_is_connected_with_one_root_and_no_cycles():
    parents = {c: p for p, c, _, _, _ in TREE}
    assert len(parents) == len(TREE), 'a link has two parents'
    roots = {p for p, _, _, _, _ in TREE} - children()
    assert roots == {BASE_FRAME}
    for child in children():
        node, seen = child, set()
        while node in parents:
            assert node not in seen, f'cycle through {node}'
            seen.add(node)
            node = parents[node]
        assert node == BASE_FRAME


def test_every_sensor_stamps_a_frame_that_exists():
    """A message whose frame_id is not in the tree is unusable: tf2 cannot place it."""
    for topic, frame in SENSOR_FRAMES.items():
        assert frame in children(), f'{topic} stamps {frame}, which is not in the tree'


def test_the_mounting_numbers_in_sensing_come_from_this_tree():
    """sensing.py hardcodes the mounts. If the URDF chain changes, these must stop agreeing."""
    cam = position_of('camera_link')
    assert cam[0] == pytest.approx(CAMERA_MOUNT_X, abs=1e-9)
    assert cam[2] == pytest.approx(CAMERA_MOUNT_Z, abs=1e-9)
    assert cam[1] == pytest.approx(0.0, abs=1e-12)
    assert position_of('lidar_link')[2] == pytest.approx(LIDAR_MOUNT_Z, abs=1e-9)


def test_sensor_heights_above_the_floor_match_the_blind_zone_maths():
    assert TRUNK_HEIGHT + position_of('camera_link')[2] == pytest.approx(camera_height(), abs=1e-9)
    assert TRUNK_HEIGHT + position_of('lidar_link')[2] == pytest.approx(lidar_height(), abs=1e-9)


def test_the_optical_frame_follows_the_ros_camera_convention():
    """z forward, x right, y down. Get this wrong and point clouds land somewhere plausible but wrong."""
    r, _ = link_transform('camera_link', 'camera_optical_frame')
    rt = [[r[j][i] for j in range(3)] for i in range(3)]      # optical <- camera_link

    def to_optical(p):
        return tuple(sum(rt[i][k] * p[k] for k in range(3)) for i in range(3))

    assert to_optical((1, 0, 0)) == pytest.approx((0, 0, 1), abs=1e-12)    # ahead -> +z
    assert to_optical((0, -1, 0)) == pytest.approx((1, 0, 0), abs=1e-12)   # right -> +x
    assert to_optical((0, 0, -1)) == pytest.approx((0, 1, 0), abs=1e-12)   # down  -> +y


def test_the_optical_frame_shares_an_origin_with_its_camera_link():
    """It is a pure rotation: a frame convention, not a second place on the robot."""
    assert position_of('camera_optical_frame') == pytest.approx(position_of('camera_link'), abs=1e-12)


def test_the_camera_points_fifteen_degrees_below_horizontal():
    """The number the whole blind-zone calculation rests on, read off the actual chain."""
    ahead = apply(chain('camera_link'), (1.0, 0.0, 0.0))
    origin = position_of('camera_link')
    drop = origin[2] - ahead[2]
    run = ahead[0] - origin[0]
    assert math.atan2(drop, run) == pytest.approx(CAMERA_TILT, abs=1e-6)


def test_the_neck_is_the_only_thing_that_moves_above_the_trunk():
    assert set(movable_joints()) == {'neck', 'head'}


def test_panning_the_neck_swings_the_camera_about_the_neck_joint():
    neck = position_of('neck')
    for angle in (-1.0, -0.4, 0.0, 0.4, 1.0):
        cam = position_of('camera_link', {'neck': angle})
        radius = math.hypot(cam[0] - neck[0], cam[1] - neck[1])
        assert radius == pytest.approx(0.225, abs=1e-6)       # 0.08 + 0.145
        assert cam[2] == pytest.approx(position_of('camera_link')[2], abs=1e-12)
    assert position_of('camera_link', {'neck': 0.8})[1] > 0   # positive pan looks LEFT


def test_tilting_the_neck_raises_and_lowers_the_camera():
    down = position_of('camera_link', {'head': 0.8})
    up = position_of('camera_link', {'head': -0.6})
    level = position_of('camera_link')
    assert down[2] < level[2] < up[2]                          # positive tilt looks DOWN


def test_the_lidar_does_not_move_when_the_head_does():
    """The reason the LiDAR is on the trunk: SLAM needs a scan frame that stays put."""
    for joints in ({}, {'neck': 1.0}, {'head': 0.8}, {'neck': -1.2, 'head': -0.6}):
        assert position_of('lidar_link', joints) == pytest.approx((0.0, 0.0, LIDAR_MOUNT_Z), abs=1e-12)
    moved = position_of('camera_link', {'neck': 1.0})
    assert moved != pytest.approx(position_of('camera_link'), abs=1e-3)   # the camera does move
