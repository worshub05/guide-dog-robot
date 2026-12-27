"""What the map should contain, worked out before SLAM builds one (pure maths, no ROS).

A SLAM map always looks plausible. It is a grey picture of walls, and whether it is right is not something
you can tell by looking. So the same method as Days 14 and 16 applies: predict what the map must contain,
then measure the real one against that prediction.

Three things are predictable from the house (home.py) and the sensor (sensing.py):

  extent      the house is 8 x 6 m, so at resolution r the occupied area spans a known number of cells
  doorways    five gaps of 0.85 m, which must still read as gaps after the costmap inflates obstacles
              by the robot's radius, or Day 18's planner will refuse to route through them
  absences    the coffee table, the bed and the shoe box are below the 0.50 m scan plane, so they must
              NOT appear. A map that contains them would mean the scan is not what we think it is.

The resolution is CHOSEN here rather than defaulted, because the doorway is the finest feature that has
to survive and it sets the number.
"""
import math

from robo_dog.home import (DOG_WIDTH, DOOR_WIDTH, HANDLER_WIDTH, X_MAX, X_MIN, Y_MAX, Y_MIN,
                           doorways, lidar_invisible_furniture, wall_segments)

RESOLUTION = 0.05        # m per cell
MAP_MARGIN = 1.0         # m of free space the mapper will carry around the house

DOG_LENGTH = 0.40


def dog_radius():
    """Circumscribed radius of the dog's own footprint."""
    return math.hypot(DOG_LENGTH, DOG_WIDTH) / 2


def pair_radius():
    """What must actually fit through a gap: the handler is wider than the dog."""
    return max(dog_radius(), HANDLER_WIDTH / 2)


def cells(metres, resolution=RESOLUTION):
    return int(round(metres / resolution))


def map_size(resolution=RESOLUTION, margin=MAP_MARGIN):
    """(width, height) of the map in cells, house plus margin."""
    return (cells(X_MAX - X_MIN + 2 * margin, resolution),
            cells(Y_MAX - Y_MIN + 2 * margin, resolution))


def free_width_through(gap, radius):
    """How much room is left in a gap once obstacles are inflated by `radius` on both sides.

    Negative means the planner sees the gap as closed, however open it really is.
    """
    return gap - 2 * radius


def passable(gap, radius, resolution=RESOLUTION, min_cells=3):
    """Is a gap still routable after inflation, with enough cells for a planner to work in?

    One free cell is not enough: a planner needs a few to place a path and tolerate discretisation.
    """
    free = free_width_through(gap, radius)
    return free > 0 and cells(free, resolution) >= min_cells


def coarsest_usable_resolution(gap=DOOR_WIDTH, radius=None, min_cells=3):
    """The largest cell size at which a doorway still leaves `min_cells` free after inflation."""
    free = free_width_through(gap, pair_radius() if radius is None else radius)
    if free <= 0:
        return 0.0
    return free / min_cells


def expected_wall_length():
    """Total length of wall the scan can see, which is all of it: every wall is 2.4 m tall."""
    return sum(hi - lo for _, _, lo, hi in wall_segments())


def expected_doorway_gaps():
    """Every gap the map must show, as (axis, fixed coordinate, centre, width)."""
    return doorways()


def must_not_appear():
    """Furniture below the scan plane. If the map shows these, something is wrong with the scan."""
    return lidar_invisible_furniture()
