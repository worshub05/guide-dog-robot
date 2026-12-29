# Day 17 - Mapping the house, and three ways to fail quietly

## Goal

Build an occupancy grid of the house with slam_toolbox, driven by the leg
odometry from Day 9 and the gpu_lidar from Day 14, and check the result
against a map written down in advance.

## Method: predict first, measure second

`scripts/check_map.py` was written and validated against a synthetic perfect
map BEFORE any real map existed. It knows the house from `robo_dog/home.py`
and the robot's geometry from `robo_dog/mapping.py`, so it can assert what a
correct map must contain:

- the four outer walls, at the coordinates the world file placed them
- five doorway openings, each wide enough for dog + handler after inflation
- and the absence of three objects the scanner physically cannot see

That last group is the point of the house. The LiDAR plane sits at 0.50 m.
The coffee table (0.40 m), the bed (0.45 m) and the shoe box (0.15 m) are all
below it, so a correct map does NOT contain them. Any map that does is lying.

## Results

Map 162 x 119 cells at 0.05 m/px, origin (-1.064, -2.988), 1330 occupied cells.

| quantity | expected | measured | error |
|---|---|---|---|
| x extent | -1.00 .. +7.00 | -1.06 .. +6.99 | 1 cell / 0.01 m |
| y extent | -3.00 .. +3.00 | -2.99 .. +2.91 | 0.01 / 0.09 m |
| doorway at x=1.00 (both) | 0.85 m built | 0.80 m | one cell of discretisation |
| doorway at x=5.00 (both) | 0.85 m built | 0.75 m | two cells |
| coffee table (0.40 m) | absent | 0/210 cells | - |
| bed (0.45 m) | absent | 2/1230 cells (0.2%) | - |
| shoe box (0.15 m) | absent | 0/54 cells | - |

Across 8 m the west and east walls land within one cell of truth, using leg
odometry that slips 9.8% (Day 9). Scan matching is doing the work; the
odometry only has to be good enough to seed it.

Each interior doorway clears dog + handler: 0.80 m measured, minus the 0.300 m
pair radius, leaves 0.20 m = 4 cells of free corridor. At the 0.10 m
resolution considered on Day 15 that would have been 2 cells, which is why the
resolution was chosen from the narrowest feature that had to survive.

Coverage mattered more than expected. The first save had 144 occupied cells
(~16% of the 44.55 m of wall) and the checker correctly refused it. A full
tour of all four rooms produced 1330.

## Three quiet failures

**1. slam_toolbox is a lifecycle node.** `launch/slam.launch.py` started it as
a plain `Node`. It registered its name in the graph and sat in the
'unconfigured' state indefinitely: no `/map` publisher, no `/scan`
subscription, and not one line of log output. Every diagnostic agreed the node
existed and nothing worked. Confirmed by running slam_toolbox's own
`online_async_launch.py`, which prints `Configuring` / `Activating` and works
immediately. The launch file now includes theirs.

**2. The checker treated unknown cells as free.** Measuring a doorway gap by
splitting the span on occupied cells counted '?' as open, so a doorway the
robot had never observed reported 1.05 m of clearance - wider than the 0.85 m
actually built - and declared itself passable. A test that answers confidently
about data it does not have is worse than one that errors. Unknown cells are
now excluded from the gap and reported separately.

**3. A function-local import shadowed a module global.** Adding
`from robo_dog.home import X_MIN, ...` inside `main()` made those names local
for the WHOLE function, including the lines above it that had been reading the
module-level values for days. `UnboundLocalError` on a line that was never
touched.

## The front door cannot be mapped, and that matters for Day 18

Four interior doorways map cleanly. The front door never does:

Driving up to it and facing it directly moved that from 19/21 to 18/21, while
every interior doorway went to 0/21 in the same run. Same robot, same scanner,
same session - the only difference is what lies beyond the opening.

An occupancy grid marks a cell free when a ray passed through it and stopped on
something further on. Nothing lies beyond the front door, so those rays are
max-range returns with no endpoint, and the cells stay unknown however long the
robot looks. The jambs either side map correctly; the gap between them cannot.

**An occupancy grid records where rays stopped, not where space is.** Any
opening onto unbounded space - a front door, a balcony, the far end of an open
corridor - reads as unknown rather than free. A planner configured to treat
unknown space as blocked will refuse to route the master out through their own
front door. That is a Nav2 configuration decision for Day 18, found by
measurement rather than by debugging it later as a mystery.

## Interview questions

**Q: Your node appeared in `ros2 node list` but published nothing and logged
nothing. How would you diagnose that?**
A: A node that registers but never acts is almost always a lifecycle node
stuck in 'unconfigured'. Check with `ros2 lifecycle get <node>`. The absence of
log output is the strongest clue: a node that configured and then failed would
complain, while one that never configured has not run any of its own code.
Compare against the package's own launch file, which will perform the
transitions.

**Q: Why is 0.05 m the map resolution?**
A: It was derived from the narrowest thing that must survive discretisation.
The 0.85 m doorways, inflated by the 0.300 m dog-plus-handler radius, leave
0.25 m of free corridor. At 0.05 m that is 5 cells; at 0.10 m it is 2, which a
planner will not reliably commit to. The coarsest usable resolution computes to
0.083 m, so 0.05 m has margin.

**Q: Your odometry slips about 10%. How are the walls within a centimetre?**
A: Scan matching, not odometry, determines the pose. The odometry only
provides an initial guess good enough for the matcher to converge and to
trigger the 0.10 m / 0.10 rad update thresholds. Accumulated odometry drift is
corrected at every successful match, which is also why the map/odom transform
exists as a separate link in the TF tree.

**Q: Why does your map deliberately omit three pieces of furniture?**
A: Because the scanner cannot see them - they all sit below the 0.50 m scan
plane - and a map should contain what the sensor observed, not what we know is
there. Writing the absences down as an assertion makes the limitation
measurable instead of a surprise, and it is the concrete argument for carrying
a depth camera: the map is necessary for routing and insufficient for safety.

**Q: Why can the front door not be mapped free?**
A: An occupancy grid is built from ray endpoints. Cells are marked free along a
ray up to where it terminated. Rays through an exterior door never terminate,
so the cells get no evidence either way and stay unknown. The fix is at the
planner, by deciding how unknown space is treated, not at the mapper.

**Q: What stopped you from accepting a map that looked plausible?**
A: The first map rendered convincingly and was 16% complete. A checker written
before the measurement, which knew the wall coordinates and the required
doorway clearances, rejected it on extent. Eyeballing an occupancy grid tests
whether it looks like a floor plan, not whether it is correct.
