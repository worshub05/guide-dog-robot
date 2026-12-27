"""The house the dog works in: a floor plan as data, not as hand-written XML.

The world file is GENERATED from this module (scripts/generate_home.py), for three reasons. The layout
can be tested - doorways wide enough for a dog AND a handler, nothing blocking a door, every named place
reachable - which a few hundred lines of hand-written SDF cannot be. The named places that Day 19 needs
for "find the kitchen" live beside the geometry that defines them, so they cannot drift apart. And a
change to a room size is one number here rather than eight coordinates in XML.

Scale is the point. A 0.85 m doorway is the real constraint on a dog leading a person through it: the dog
is about 0.32 m across with its legs out, but the pair needs room for a 0.60 m handler walking behind.

Heights matter too, because the LiDAR scans a plane at 0.50 m. Furniture shorter than that is INVISIBLE
to it at any range: the coffee table, the bed and the shoe box are in the house precisely so that the map
SLAM builds on Day 17 is knowably incomplete, and so that Day 29's depth-based hazard detection has
something to find that the map does not contain.

Coordinates: metres, origin at the dog's spawn point in the corridor, x east, y north.
"""
import math

WALL_HEIGHT = 2.4
WALL_THICK = 0.12
DOOR_WIDTH = 0.85

# Outer extent of the house
X_MIN, X_MAX = -1.0, 7.0
Y_MIN, Y_MAX = -3.0, 3.0

# A corridor runs east-west through the middle, with two rooms off each side.
CORRIDOR_HALF = 0.6
MID_X = 3.0          # the wall dividing each side into two rooms

ROOMS = {
    'corridor':    (X_MIN, -CORRIDOR_HALF, X_MAX, CORRIDOR_HALF),
    'living_room': (X_MIN, Y_MIN, MID_X, -CORRIDOR_HALF),
    'bedroom':     (MID_X, Y_MIN, X_MAX, -CORRIDOR_HALF),
    'kitchen':     (X_MIN, CORRIDOR_HALF, MID_X, Y_MAX),
    'bathroom':    (MID_X, CORRIDOR_HALF, X_MAX, Y_MAX),
}

# Walls as lines with door gaps cut out of them.
# ('h'|'v', fixed coordinate, from, to, [door centres along the line])
WALL_SPECS = [
    ('h', Y_MIN, X_MIN, X_MAX, []),                    # south outside wall
    ('h', Y_MAX, X_MIN, X_MAX, []),                    # north outside wall
    ('v', X_MIN, Y_MIN, Y_MAX, [0.0]),                 # west outside wall, with the FRONT DOOR
    ('v', X_MAX, Y_MIN, Y_MAX, []),                    # east outside wall
    ('h', -CORRIDOR_HALF, X_MIN, X_MAX, [1.0, 5.0]),   # corridor's south side: living room, bedroom
    ('h', CORRIDOR_HALF, X_MIN, X_MAX, [1.0, 5.0]),    # corridor's north side: kitchen, bathroom
    ('v', MID_X, Y_MIN, -CORRIDOR_HALF, []),           # living room | bedroom
    ('v', MID_X, CORRIDOR_HALF, Y_MAX, []),            # kitchen | bathroom
]

# name, centre (x, y), footprint (length along x, width along y), height
FURNITURE = [
    ('sofa',         (0.50, -2.48), (2.00, 0.85), 0.80),
    ('coffee_table', (-0.10, -1.60), (1.00, 0.50), 0.40),  # BELOW the scan plane
    ('bed',          (5.20, -2.15), (2.00, 1.50), 0.45),   # BELOW the scan plane
    ('wardrobe',     (6.60, -1.35), (0.60, 1.20), 1.80),
    ('counter',      (1.00, 2.62), (3.00, 0.60), 0.90),
    ('dining_table', (0.80, 1.60), (1.20, 0.80), 0.75),
    ('chair_west',   (-0.10, 1.60), (0.45, 0.45), 0.90),
    ('chair_east',   (1.70, 1.60), (0.45, 0.45), 0.90),
    ('bath',         (5.50, 2.50), (1.70, 0.75), 0.55),
    ('shoe_box',     (2.00, -0.28), (0.40, 0.25), 0.15),   # a trip hazard in the corridor,
                                                           # kept clear of the wall so that its
                                                           # ABSENCE from the map is measurable
]

# Where "find the kitchen" means. (x, y, yaw the dog should face on arrival)
PLACES = {
    'front_door':  (-0.60, 0.00, math.pi),
    'hall':        (0.00, 0.00, 0.0),
    'living_room': (2.00, -1.80, -math.pi / 2),
    'bedroom':     (4.60, -1.00, -math.pi / 2),
    'kitchen':     (2.50, 1.00, math.pi / 2),
    'bathroom':    (4.50, 1.40, math.pi / 2),
    'sofa':        (1.90, -2.40, math.pi),
    'bed':         (3.80, -2.15, 0.0),
}

LIDAR_PLANE = 0.50      # m, must match sensing.lidar_height()
HANDLER_WIDTH = 0.60    # m, the person walking behind
DOG_WIDTH = 0.32        # m, legs out


def wall_segments():
    """Every wall as an axis-aligned segment (axis, fixed, start, end), with door gaps removed."""
    out = []
    for axis, fixed, lo, hi, doors in WALL_SPECS:
        cuts = []
        for d in sorted(doors):
            cuts.append((d - DOOR_WIDTH / 2, d + DOOR_WIDTH / 2))
        pos = lo
        for a, b in cuts:
            if a > pos:
                out.append((axis, fixed, pos, a))
            pos = b
        if pos < hi:
            out.append((axis, fixed, pos, hi))
    return out


def doorways():
    """Every door gap as (axis, fixed coordinate, centre, width)."""
    out = []
    for axis, fixed, lo, hi, doors in WALL_SPECS:
        for d in doors:
            out.append((axis, fixed, d, DOOR_WIDTH))
    return out


def footprint(item):
    """(x0, y0, x1, y1) of one furniture entry."""
    _, (cx, cy), (sx, sy), _ = item
    return (cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)


def overlaps(a, b, margin=0.0):
    ax0, ay0, ax1, ay1 = a
    bx0, by0, bx1, by1 = b
    return (ax0 - margin < bx1 and bx0 - margin < ax1
            and ay0 - margin < by1 and by0 - margin < ay1)


def room_of(x, y):
    """Which room a point is in, or None if it is outside the house."""
    for name, (x0, y0, x1, y1) in ROOMS.items():
        if x0 <= x <= x1 and y0 <= y <= y1:
            return name
    return None


def inside_house(x, y):
    return X_MIN < x < X_MAX and Y_MIN < y < Y_MAX


def inside_furniture(x, y, margin=0.0):
    """The name of the furniture a point sits in, or None."""
    for item in FURNITURE:
        x0, y0, x1, y1 = footprint(item)
        if x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin:
            return item[0]
    return None


def visible_to_lidar(item, plane=LIDAR_PLANE):
    """Does this furniture reach the LiDAR's scan plane?"""
    return item[3] >= plane


def lidar_invisible_furniture(plane=LIDAR_PLANE):
    return [item[0] for item in FURNITURE if not visible_to_lidar(item, plane)]


def pair_clearance():
    """How wide a gap the dog and its handler need to pass through together, with a margin."""
    return max(DOG_WIDTH, HANDLER_WIDTH) + 0.15
