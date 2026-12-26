"""Where the sensors are and what they therefore cannot see (pure maths, no ROS).

A guide dog's job is to spot hazards for someone who cannot. So the question that matters about a sensor
is not its specification but its BLIND ZONE: how close to its own feet the dog stops being able to see,
and what kinds of hazard it is physically incapable of detecting.

Two sensors, mounted in deliberately different places:

  depth camera, on the HEAD      the whole point of a neck is to look around, and only a depth camera can
                                 see a DROP (a step down, an open stairwell), which is the hazard that
                                 actually injures a blind handler
  2D LiDAR, on the TRUNK         SLAM wants a sensor frame that does not swing when the dog glances
                                 sideways, and the trunk centre is where mass costs the stability
                                 margin nothing (dog_body.py)

Both mounts were MOVED after the first simulator check, which found the dog looking at itself:

  the camera read 0.051 m (its near clip plane) across the lower frame, because the muzzle stuck out
  6.5 cm in front of it and only 2.8 cm below. It now sits AT the muzzle tip, so no part of the dog is
  in front of it.

  the LiDAR returned 0.210 m across 30 of 360 rays, centred on straight ahead, because its plane at
  0.38 m clipped the top of the neck at 0.385 m. It now sits on a mast at 0.50 m, clearing the head's
  collision box at 0.455 m. The cost is 12 cm more blindness to low obstacles; the gain is losing a
  30 degree blind wedge in the one direction that matters most. The camera is the obstacle sensor
  anyway, so the trade is worth it.

Numbers here must match urdf/robo_dog.urdf.xacro.
"""
import math

TRUNK_HEIGHT = 0.28        # m, trunk centre above the floor at the 0.26 m stand (+0.02 foot radius)

CAMERA_MOUNT_X = 0.425     # m ahead of the trunk centre: AT THE MUZZLE TIP, see below
CAMERA_MOUNT_Z = 0.13      # m above the trunk centre, on the head
CAMERA_TILT = math.radians(15)   # built-in downward tilt at the neutral head pose
CAMERA_VFOV = math.radians(60)
CAMERA_HFOV = 1.32         # rad (75.6 deg), chosen so a 320x240 image gives exactly 60 deg vertically
CAMERA_RANGE = 8.0         # m

LIDAR_MOUNT_Z = 0.22       # m above the trunk centre, on a mast that clears the head
LIDAR_RANGE = 10.0         # m

NECK_TILT_MIN = -0.6       # rad, looking up
NECK_TILT_MAX = 0.8        # rad, looking down


def camera_height(trunk_height=TRUNK_HEIGHT):
    return trunk_height + CAMERA_MOUNT_Z


def lidar_height(trunk_height=TRUNK_HEIGHT):
    return trunk_height + LIDAR_MOUNT_Z


def floor_view(tilt_down=CAMERA_TILT, height=None, vfov=CAMERA_VFOV):
    """Where the camera's view meets the floor: (near, far) in metres ahead of the camera.

    The bottom ray sits (tilt + vfov/2) below horizontal and the top ray (tilt - vfov/2). A top ray at or
    above horizontal never meets the floor, which is returned as infinity. The NEAR figure is the one that
    matters: closer than that, the dog is blind to the floor and to anything lying on it.
    """
    h = camera_height() if height is None else height
    out = []
    for angle in (tilt_down + vfov / 2, tilt_down - vfov / 2):
        out.append(h / math.tan(angle) if angle > 1e-6 else float('inf'))
    return out[0], out[1]


def floor_view_with_neck(neck_tilt, **kw):
    """The same, with the neck tilted. Positive neck tilt looks down."""
    return floor_view(tilt_down=CAMERA_TILT + neck_tilt, **kw)


def neck_floor_range():
    """(closest, furthest) floor distance the dog can bring into view by moving its neck alone."""
    closest = floor_view_with_neck(NECK_TILT_MAX)[0]
    furthest = floor_view_with_neck(NECK_TILT_MIN)[0]
    return closest, furthest


def lidar_min_visible_height(height=None):
    """How tall an object must be to show up in a flat 2D scan. Independent of distance.

    A 2D LiDAR is a plane. Anything shorter than the plane is invisible at any range, and a hole in the
    floor is invisible at any range, because a scan can only report things that reflect back TO the plane.
    """
    return lidar_height() if height is None else height


def stopping_distance(speed, reaction_time=0.5, decel=0.15):
    """How far the dog travels between spotting a hazard and stopping (m).

    reaction_time defaults to the walk node's command timeout, decel to its acceleration limit.
    """
    return speed * reaction_time + (speed * speed) / (2 * decel)


def max_safe_speed(sight_distance=None, reaction_time=0.5, decel=0.15):
    """The fastest the dog may walk and still stop within the distance it can see the floor.

    Solves speed*t + speed^2/(2a) = sight_distance for speed.
    """
    d = floor_view()[0] if sight_distance is None else sight_distance
    a, b, c = 1.0 / (2 * decel), reaction_time, -d
    return (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)
