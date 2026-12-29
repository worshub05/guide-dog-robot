#!/usr/bin/env python3
"""Measure a saved SLAM map against what robo_dog/mapping.py says it must contain.

    python3 scripts/check_map.py ~/robodog_ws/maps/home.yaml

A SLAM map always looks plausible: it is a grey picture of walls, and you cannot tell by looking whether
it is right. This checks three things that ARE knowable in advance from the house:

  extent     the mapped occupied cells should span the 8 x 6 m house
  doorways   all five 0.85 m gaps must appear as gaps, and must still be passable once a planner
             inflates the obstacles by the pair's radius
  absences   the coffee table, the bed and the shoe box sit below the 0.50 m scan plane, so they must
             NOT be in the map. If they are, the scan is not the plane we think it is.

Reads the .yaml and its .pgm directly, so it needs no ROS.
"""
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from robo_dog.home import (FURNITURE, WALL_THICK, X_MAX, X_MIN, Y_MAX, Y_MIN, footprint,  # noqa: E402
                           wall_segments)
from robo_dog.mapping import (RESOLUTION, cells, doorways, free_width_through,  # noqa: E402
                              must_not_appear, pair_radius, passable)


def read_pgm(path):
    """Binary PGM (P5) -> (width, height, list of rows of ints)."""
    with open(path, 'rb') as f:
        data = f.read()
    fields, pos = [], 0
    while len(fields) < 4:
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        fields.append(data[start:pos])
    pos += 1
    magic, w, h = fields[0], int(fields[1]), int(fields[2])
    if magic != b'P5':
        raise ValueError(f'expected a binary PGM (P5), got {magic!r}')
    pix = data[pos:pos + w * h]
    return w, h, [list(pix[r * w:(r + 1) * w]) for r in range(h)]


def near_a_wall(x, y, margin):
    """Is this point close enough to a wall that a map cell there could be the wall itself?

    A cell shared with a wall proves nothing about the furniture, so those samples are discarded.
    """
    for axis, fixed, lo, hi in wall_segments():
        if axis == 'h':
            if lo - margin <= x <= hi + margin and abs(y - fixed) <= WALL_THICK / 2 + margin:
                return True
        else:
            if lo - margin <= y <= hi + margin and abs(x - fixed) <= WALL_THICK / 2 + margin:
                return True
    return False


class Map:
    def __init__(self, yaml_path):
        meta = yaml.safe_load(open(yaml_path))
        folder = os.path.dirname(os.path.abspath(yaml_path))
        self.res = meta['resolution']
        self.origin = meta['origin']
        self.occupied_thresh = meta.get('occupied_thresh', 0.65)
        self.free_thresh = meta.get('free_thresh', 0.25)
        self.negate = meta.get('negate', 0)
        self.w, self.h, self.rows = read_pgm(os.path.join(folder, meta['image']))

    def occupancy(self, x, y):
        col = int((x - self.origin[0]) / self.res)
        row = self.h - 1 - int((y - self.origin[1]) / self.res)
        if not (0 <= col < self.w and 0 <= row < self.h):
            return None
        v = self.rows[row][col]
        return v / 255.0 if self.negate else (255 - v) / 255.0

    def is_occupied(self, x, y):
        p = self.occupancy(x, y)
        return p is not None and p > self.occupied_thresh

    def is_free(self, x, y):
        p = self.occupancy(x, y)
        return p is not None and p < self.free_thresh


def main(path):
    m = Map(path)
    ok = True
    print(f'map {m.w} x {m.h} cells at {m.res} m, origin {m.origin[:2]}')
    if abs(m.res - RESOLUTION) > 1e-6:
        print(f'  NOTE: resolution {m.res} differs from the {RESOLUTION} the doorway maths assumes')

    print('\n--- extent ---')
    occ = [(m.origin[0] + col * m.res, m.origin[1] + (m.h - 1 - row) * m.res)
           for row in range(m.h) for col in range(m.w)
           if (255 - m.rows[row][col]) / 255.0 > m.occupied_thresh]
    if not occ:
        print('  NO OCCUPIED CELLS AT ALL - did the dog see anything?')
        return 1
    xs = [p[0] for p in occ]
    ys = [p[1] for p in occ]
    print(f'  occupied cells: {len(occ)}')
    print(f'  x from {min(xs):+.2f} to {max(xs):+.2f}   (house walls at {X_MIN:+.2f} to {X_MAX:+.2f})')
    print(f'  y from {min(ys):+.2f} to {max(ys):+.2f}   (house walls at {Y_MIN:+.2f} to {Y_MAX:+.2f})')
    for label, got, want in (('x min', min(xs), X_MIN), ('x max', max(xs), X_MAX),
                             ('y min', min(ys), Y_MIN), ('y max', max(ys), Y_MAX)):
        if abs(got - want) > 0.30:
            print(f'  {label} is {abs(got - want):.2f} m off: part of the house was not mapped')
            ok = False

    print('\n--- doorways ---')
    for axis, fixed, centre, width in doorways():
        span = []
        steps = int(width / m.res) + 4
        for i in range(steps):
            t = centre - width / 2 - 2 * m.res + i * m.res
            x, y = (t, fixed) if axis == 'h' else (fixed, t)
            span.append('#' if m.is_occupied(x, y) else ('.' if m.is_free(x, y) else '?'))
        line = ''.join(span)
        # A '?' is unobserved, not open. Counting it as a gap let an entirely unseen doorway
        # report 1.05 m of clearance and call itself passable, which is worse than no answer.
        gap = max((len(s) for s in line.replace('?', '#').split('#')), default=0) * m.res
        unknown = line.count('?')
        free = free_width_through(gap, pair_radius())
        bounds = (X_MIN, X_MAX) if axis == 'v' else (Y_MIN, Y_MAX)
        exterior = any(abs(fixed - b) < 1e-6 for b in bounds)
        if exterior and unknown > len(line) / 2:
            # An occupancy grid marks a cell free only where a ray passed through it and stopped
            # on something beyond. Nothing lies beyond a door to the outside, so those rays are
            # max-range returns with no endpoint, and the opening stays unknown however long the
            # robot stares at it. Measured 2026-12-29: after the dog faced this door directly,
            # all four interior doorways reached 0/21 unobserved while this one moved 19 -> 18.
            # Consequence for Nav2: a planner that treats unknown as blocked cannot route the
            # master out through their own front door.
            verdict = 'exterior opening - unknown by construction, not a mapping fault'
        elif unknown > len(line) / 2:
            verdict = 'NOT OBSERVED - drive through it'
            ok = False
        elif passable(gap, pair_radius(), m.res):
            verdict = 'passable'
        else:
            verdict = 'NOT PASSABLE'
            ok = False
        print(f'  door at {axis}={fixed:+.2f}, centre {centre:+.2f}: {"".join(span)}')
        print(f'    confirmed-free gap {gap:.2f} m (built {width:.2f}), {unknown}/{len(line)} cells '
              f'unobserved, {free:.2f} m after inflation = {cells(free, m.res)} cells -> {verdict}')

    print('\n--- things that must NOT be in the map ---')
    by_name = {f[0]: f for f in FURNITURE}
    for name in must_not_appear():
        x0, y0, x1, y1 = footprint(by_name[name])
        hits = total = skipped = 0
        yy = y0
        while yy <= y1:
            xx = x0
            while xx <= x1:
                if near_a_wall(xx, yy, m.res):
                    skipped += 1
                else:
                    total += 1
                    hits += 1 if m.is_occupied(xx, yy) else 0
                xx += m.res
            yy += m.res
        if total == 0:
            print(f'  {name:<14} sits entirely against a wall: absence is not measurable here')
            continue
        share = 100 * hits / total
        note = f', {skipped} wall-adjacent samples discarded' if skipped else ''
        flag = '' if share < 10 else '   <-- IT IS IN THE MAP'
        if share >= 10:
            ok = False
        seen = sum(1 for yy2 in [y0 + i * m.res for i in range(int((y1 - y0) / m.res) + 1)]
                   for xx2 in [x0 + i * m.res for i in range(int((x1 - x0) / m.res) + 1)]
                   if not near_a_wall(xx2, yy2, m.res)
                   and (m.is_free(xx2, yy2) or m.is_occupied(xx2, yy2)))
        cover = 100 * seen / total
        weak = '' if cover > 50 else f'  (only {cover:.0f}% of it was ever observed: weak evidence)'
        print(f'  {name:<14} {hits}/{total} cells occupied ({share:.0f}%){note}{flag}{weak}')

    print('\n' + ('THE MAP IS WHAT IT SHOULD BE' if ok else 'THE MAP DISAGREES - see the marks above'))
    return 0 if ok else 1


if __name__ == '__main__':
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
