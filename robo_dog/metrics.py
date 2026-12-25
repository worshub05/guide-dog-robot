"""Run metrics (pure maths, no ROS): summarise how well a walk went.

Day 11 added two feedback loops whose gains were guesses from a rough model. To tune them we need a
number that says "this walk was better than that one", measured the same way every time. These are the
numbers that matter for a walking quadruped:

    tilt      how level the trunk stayed (RMS and peak roll and pitch)
    rocking   how much the body was swinging about (RMS gyro magnitude)
    straight  how far it strayed sideways from the line it was asked to walk
    heading   how far its final heading ended from the one it was asked to hold
    distance  how far it actually went, and how fast

Lower is better for all but distance and speed. Tuning is then a search for gains that reduce tilt and
sideways deviation without costing distance.
"""
import math


class Running:
    """Count, mean, RMS, peak and range of a stream of numbers, without storing them all."""

    def __init__(self):
        self.n = 0
        self._sum = 0.0
        self._sumsq = 0.0
        self.lo = float('inf')
        self.hi = float('-inf')

    def push(self, x):
        self.n += 1
        self._sum += x
        self._sumsq += x * x
        self.lo = min(self.lo, x)
        self.hi = max(self.hi, x)
        return self

    @property
    def mean(self):
        return self._sum / self.n if self.n else 0.0

    @property
    def rms(self):
        return math.sqrt(self._sumsq / self.n) if self.n else 0.0

    @property
    def peak(self):
        """Largest magnitude seen, whichever side of zero it was on."""
        if not self.n:
            return 0.0
        return max(abs(self.lo), abs(self.hi))

    @property
    def span(self):
        return (self.hi - self.lo) if self.n else 0.0


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def path_length(points):
    """Total distance walked along a list of (x, y) points."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def straight_line_distance(points):
    """Distance from the first point to the last."""
    return math.dist(points[0], points[-1]) if len(points) >= 2 else 0.0


def lateral_deviation(points, heading=0.0):
    """Perpendicular distance of each point from the straight line the dog was asked to walk.

    The line runs through the first point along `heading`. Returns (rms, peak) in metres. This is the
    number that says whether the dog walks straight: a dog that veers has a large deviation even though
    its forward distance looks fine.
    """
    if len(points) < 2:
        return 0.0, 0.0
    x0, y0 = points[0]
    nx, ny = -math.sin(heading), math.cos(heading)      # unit normal to the commanded line
    r = Running()
    for x, y in points:
        r.push((x - x0) * nx + (y - y0) * ny)
    return r.rms, r.peak


def summarise(roll, pitch, gyro, points, final_yaw, target_yaw, duration, heading=0.0):
    """Collect the run into a dict of plain numbers, angles in degrees and distances in metres."""
    deg = math.degrees
    rms_lat, peak_lat = lateral_deviation(points, heading)
    straight = straight_line_distance(points)
    return {
        'roll_rms_deg': deg(roll.rms),
        'roll_peak_deg': deg(roll.peak),
        'pitch_rms_deg': deg(pitch.rms),
        'pitch_peak_deg': deg(pitch.peak),
        'gyro_rms_dps': deg(gyro.rms),
        'lateral_rms_m': rms_lat,
        'lateral_peak_m': peak_lat,
        'heading_err_deg': deg(abs(wrap_angle(final_yaw - target_yaw))),
        'distance_m': straight,
        'path_m': path_length(points),
        'speed_mps': straight / duration if duration > 0 else 0.0,
        'duration_s': duration,
        'samples': roll.n,
    }


ORDER = ['roll_rms_deg', 'roll_peak_deg', 'pitch_rms_deg', 'pitch_peak_deg', 'gyro_rms_dps',
         'lateral_rms_m', 'lateral_peak_m', 'heading_err_deg', 'distance_m', 'path_m',
         'speed_mps', 'duration_s', 'samples']


def format_summary(s):
    """A readable block, one metric per line, with units already in the key names."""
    width = max(len(k) for k in ORDER)
    return '\n'.join(f'  {k:<{width}}  {s[k]:9.3f}' for k in ORDER)


def csv_header():
    return 'label,' + ','.join(ORDER)


def csv_row(label, s):
    return label + ',' + ','.join(f'{s[k]:.4f}' for k in ORDER)


# --- recording gates (pure, so they can be tested without a simulator) ---

def should_start(speed, clock, threshold):
    """Begin recording only when the dog is really moving AND the clock has started.

    The clock test is the one that was missing: under use_sim_time the node's clock reads zero until
    the first /clock message arrives. Latching a start time of zero makes the very next sample compute
    an elapsed time of millions of seconds, which ends the run immediately with no data. This is the
    same mistake as Day 10, so it is a tested function now rather than a line to remember.
    """
    return clock > 0.0 and speed > threshold


def is_complete(elapsed, duration):
    """True when the recording window is done. A negative or absurd elapsed means a clock problem."""
    if elapsed < 0.0 or elapsed > duration * 100:
        raise ValueError(f'implausible elapsed time {elapsed:.1f} s: the clock jumped')
    return elapsed >= duration
