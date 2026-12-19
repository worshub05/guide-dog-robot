# Day 10: The simulation clock

## What went wrong
Every node up to Day 9 advanced its gait with `time.monotonic()`, the wall clock, while Gazebo's physics
runs on its own simulation clock at a real-time factor below 1. The two clocks disagree, so the gait was
being executed faster in the world the dog actually walks in than it was designed for. The `/odom` and TF
messages were stamped with wall time as well, which SLAM and Nav2 cannot use alongside sim-time sensor data.

## How it showed up
Not as an error message. Three estimates of how far the legs had travelled disagreed, and one combination
was physically impossible: ground truth said the body moved 1.34 m while the cycle count said the legs had
only pushed 0.86 m. A body cannot travel further than its legs pushed it, so the measurement had to be wrong
rather than the dog.

## The fix
Every node now forces `use_sim_time` on and reads time from its own ROS clock:

    super().__init__('walk', parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    def ros_now(node):
        return node.get_clock().now().nanoseconds * 1e-9

With `use_sim_time`, `create_timer(0.01, ...)` also fires every 0.01 SIMULATION seconds, so the control loop
runs at 100 Hz in the dog's own world however fast the computer manages. One guard is needed: the clock reads
zero until the first `/clock` message arrives, so a node must not latch its start time before then, or its
whole timeline jumps forward the moment the clock starts.

## Measuring the real-time factor
`gz topic -e -t /world/flat/stats` reported 0.27 to 0.29, but that reading is distorted by the cost of
dumping the topic. A node whose log interval is set in sim time measures it for free: the `walk` node logs
every 2.0 s of sim time, and the wall gaps were 2.40, 2.43, 2.40, 2.44, 2.44 s, giving 2.0/2.42 = **0.83**.
That agrees with the IMU, which is configured for 100 Hz and arrives at 83 Hz of wall time.

So the wall-clock gait was running about 1.2 times too fast, not the 3.6 times the distorted reading suggested.

## Interview questions
1. What is `use_sim_time`, and what breaks when a ROS node ignores it?
2. Why must sensor timestamps and control timestamps share a clock?
3. What is a real-time factor, and how would you measure it without disturbing it?
4. A node reads `get_clock().now()` as zero at startup under sim time. Why, and what must it do?
5. How would you detect a clock mismatch from the robot's behaviour alone?
6. Why is "the body travelled further than its legs pushed it" a useful invariant to check?
