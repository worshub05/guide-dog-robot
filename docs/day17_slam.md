# Day 17: SLAM (in progress)

## State
The map-side code is written and tested: `robo_dog/mapping.py` and its tests, `config/slam.yaml`,
`launch/slam.launch.py`, and `scripts/check_map.py` (validated against a synthetic perfect map).
slam_toolbox now runs correctly. **No map has been built and saved yet** - that is the next step.

## What the map must contain, decided before building one
A SLAM map always looks plausible: it is a grey picture of walls, and you cannot tell by looking whether
it is right. So `mapping.py` states in advance what is knowable from the house and the sensor:

- **extent**: the occupied cells should span the 8 x 6 m house
- **doorways**: five 0.85 m gaps, which must survive costmap inflation or Day 18's planner refuses them
- **absences**: the coffee table, the bed and the shoe box are below the 0.50 m scan plane, so they must
  NOT appear. A map containing them would mean the scan is not the plane we think it is.

### The resolution is derived, not defaulted
0.05 m per cell is chosen because the doorway is the finest feature that has to survive. An 0.85 m door,
inflated by the pair's 0.30 m radius, leaves 0.25 m of free width. That is 5 cells at 0.05 m and only 2
at 0.10 m, where a planner would have nowhere to put a path. The coarsest usable resolution is 0.083 m.

Note the radius is the PAIR's, not the dog's. The dog's own circumscribed radius is 0.256 m, but the
handler is 0.60 m wide, so inflating by the dog alone would be optimistic in exactly the place it matters.

## Two days of debugging, and what they were
Both worth recording, because neither was a robot problem.

**A hand-written config made slam_toolbox hang during construction.** The node registered its name in the
graph and then never created its `/map` publisher or its `/scan` subscription: 1 publisher and 0
subscribers on `/scan`, no `/map` topic, and a `ros2 param list` that answered "Node not found". Running
slam_toolbox's own shipped `online_async_launch.py` worked immediately, which proved the package and the
machine were fine and the config was not. `config/slam.yaml` is now derived from their file with two
changes. Which of my parameters caused the hang is still unknown and worth bisecting one day.

**`Failed to compute odom pose`, on every single scan.** slam_toolbox defaults `base_frame` to
`base_footprint`. This robot's base is `base_link`. It was asking tf2 for a frame that does not exist, so
it ran perfectly and could place nothing. One word.

## Two mistakes in the debugging method, which cost more time than the bugs
- **I wrote a config from scratch when a working one ships with the package.** Starting from theirs and
  changing two lines would have skipped the whole hang.
- **Redirecting output to a file hid the error.** C++ logging is line-buffered to a terminal and fully
  buffered to a pipe, so `> /tmp/slam.log` swallowed everything for several rounds. The
  `Failed to compute odom pose` message was almost certainly there all along.
  `RCUTILS_LOGGING_BUFFERED_STREAM=0` with `stdbuf -o0 -e0` is the fix.
- The ROS CLI's graph queries proved unreliable while things were starting and stopping - `ros2 topic
  info` gave three different answers to the same question. A four-line rclpy node calling
  `get_topic_names_and_types()` and `count_subscribers()` was trustworthy where the CLI was not.

## Still to do
Drive the dog around the house, save the map, and run `scripts/check_map.py` against it.

## What we checked (193 tests)
- The pair's radius, not the dog's, is what has to fit through a gap.
- An 0.85 m doorway leaves exactly 0.25 m after inflation: passable, but 5 cells and no more.
- A 0.60 m door would close entirely, which is a real cupboard-door width.
- The resolution is set by the doorway: 0.05 and 0.08 pass, 0.10 does not.
- The map covers the house plus a margin: 200 x 160 cells.
- All five doorways are 0.85 m, and all 44.55 m of wall is tall enough for the scan to see.
- Exactly three items must be absent from the map.

## Interview questions
1. Why is map resolution a derived number rather than a default?
2. What radius should a costmap inflate by, for a robot leading a person?
3. A SLAM node runs, logs nothing, and produces no map. How do you tell a hang from an idle wait?
4. What does "Failed to compute odom pose" mean, and what are the three things that cause it?
5. Why can redirecting a ROS node's output to a file hide its errors?
6. How would you know a SLAM map is wrong, given that a wrong map looks like a right one?
