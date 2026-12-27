# Day 16: The transform tree, and looking at it

## Idea
A wrong transform produces no error anywhere. The depth cloud still looks like a cloud, the scan still
looks like a scan, SLAM still builds a map - and the map is simply in the wrong place. Nothing downstream
complains, because nothing downstream can tell. Day 17 and Day 18 both sit on this tree, so a mistake here
would surface a week later as "the map is skewed" rather than as a transform bug.

So the same method that found the three self-occlusions on Day 14 applies to frames: declare what the
geometry should be, then compare it against what the system actually reports.

## The tree as data
`robo_dog/frames.py` holds the chain from `base_link` to every sensor, matching the URDF, with a small
SE(3) composer. Two things fall out of that:

**It cross-checks the blind-zone maths.** `sensing.py` hardcodes the camera at 0.425 m forward and 0.13 m
up, and the LiDAR at 0.22 m up. Those numbers are now DERIVED from the chain in the tests, so moving a
joint in the URDF without updating the blind-zone figures makes a test fail instead of silently
invalidating Day 14's conclusions.

**It states the optical convention explicitly.** Robot frames are x forward, y left, z up. ROS camera
optical frames are z forward, x right, y down - a different thing entirely, and the reason
`camera_optical_frame` exists as a pure rotation sharing an origin with `camera_link`. Getting this wrong
puts a point cloud somewhere plausible but wrong, which is the worst kind of wrong. A test pins all three
axes.

## What the live check found
`scripts/check_frames.py` queries tf2 and compares:

| frame | expected (base_link) | actual | error |
|---|---|---|---|
| trunk | (0.000, 0.000, 0.000) | same | 0.0 mm |
| imu_link | (0.000, 0.000, 0.050) | same | 0.0 mm |
| lidar_link | (0.000, 0.000, 0.220) | same | 0.0 mm |
| neck | (0.200, 0.000, 0.050) | same | 0.0 mm |
| head | (0.280, 0.000, 0.100) | same | 0.0 mm |
| camera_link | (0.425, 0.000, 0.130) | same | 0.0 mm |
| camera_optical_frame | (0.425, 0.000, 0.130) | same | 0.0 mm |
| tail | (-0.200, 0.000, 0.050) | same | 0.0 mm |

`odom -> base_link` present. Camera stamps `camera_optical_frame`, IMU `imu_link`, scan `lidar_link`.
**ALL FRAMES AGREE.**

Worth noting what a 0.0 mm result does and does not prove. It proves the URDF, `frames.py` and the live
tf2 tree are consistent with each other. It does not prove any of them matches the real sensor placement -
that was Day 14's job, done by pointing the camera at a floor whose distance was known.

## The LiDAR does not move when the head does
A test asserts that panning or tilting the neck leaves `lidar_link` exactly where it was, while
`camera_link` moves. That is the Day 14 mounting decision expressed as a property rather than a comment:
SLAM needs a scan frame that stays put, so the LiDAR is on the trunk; looking around is the point of a
neck, so the camera is on the head.

## Seeing it
`rviz/dog.rviz` shows the robot model, the frame axes, the laser scan, the depth cloud, the camera image
and the odometry trail, with `odom` as the fixed frame.

    bash ~/robodog_ws/homestart.sh        # or simstart.sh
    ros2 run robo_dog odom                 # publishes odom -> base_link; RViz needs it
    bash ~/robodog_ws/rvizstart.sh

On WSL the DepthCloud display is by far the most expensive; turn it off first if RViz struggles.

## What Day 17 needs from this
SLAM consumes `/scan` stamped in `lidar_link`, the static chain down to it, and `odom -> base_link` as its
motion estimate. All three are now verified. SLAM will then publish `map -> odom` ABOVE this tree,
correcting the drift that Day 9 built in deliberately - which is why `frames.py` already names `map` even
though nothing publishes it yet.

## What we checked (184 tests)
- The tree is connected, has exactly one root, and contains no cycles.
- Every sensor stamps a frame that exists in the tree.
- The mounting numbers in `sensing.py` are reproduced by the chain.
- Sensor heights above the floor match the blind-zone maths.
- The optical frame follows the ROS convention on all three axes, and shares its origin with its link.
- The camera points exactly 15 degrees below horizontal, read off the chain rather than asserted.
- Panning the neck swings the camera on a 0.225 m radius about the neck joint, and positive pan looks left.
- Positive tilt looks down.
- The LiDAR is unmoved by any neck pose, while the camera is not.

## Limits
The tree is static apart from the neck: the legs are in the URDF and published by
`robot_state_publisher`, but `frames.py` does not model them, because nothing needs a leg transform yet.
Day 29 might, if hazard detection wants to know where the feet are about to land.

## Interview questions
1. Why does a wrong transform not cause an error? What does it cause instead?
2. What is a camera optical frame, how does it differ from the link frame, and why do both exist?
3. What is the map -> odom -> base_link chain, and which link is each node allowed to publish?
4. Your point cloud appears rotated 90 degrees. Where do you look first?
5. Why must the scan frame be rigid with respect to the robot base for SLAM?
6. A frame check passes at 0.0 mm. What has that proved, and what has it not?
