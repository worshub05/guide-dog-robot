# Day 9: IMU and leg odometry

## Idea
Days 6 to 8 were open loop: the dog was told to walk and we measured the result by reading Gazebo's
ground truth, which a real robot does not have. Day 9 gives the dog its own estimate of how it is moving,
from its legs and an IMU. This is the first sensing in the project, and it is what SLAM and Nav2 build on.

## The physics
A foot that is planted does not move in the world. If the body has linear velocity v and angular velocity
w, and the foot sits at p in the body frame, the foot's world velocity must be zero:

    v + w x p + p_dot = 0        =>        v = -p_dot - w x p

p comes from forward kinematics, p_dot from the joint velocities through the leg Jacobian (a numerical
central difference, checked against finite differences in the tests), and w from the IMU's gyro. Every
stance leg gives its own estimate of v and we average them.

## Deciding which feet are on the ground
There are no contact sensors, so the stance set is inferred from two physical facts: a loaded foot is
near the lowest foot, and a loaded foot is neither rising nor falling. A leg counts as stance when it is
within 15 mm of the lowest foot AND its vertical speed in the body frame is under 10 mm/s.

The second test is the one that matters. With the height test alone, a foot that has just lifted is still
low but is already swinging forward, and averaging it in **loses 22% of the speed** (0.062 m/s measured for
a 0.080 m/s walk). Both tests together recover the commanded speed exactly. This is a test in the suite,
so the mistake cannot come back unnoticed.

If both tests reject every leg, which noisy joint velocities can cause, the estimator falls back to the
single lowest foot, because the dog is always standing on something. With Gaussian noise of 0.05 rad/s on
the joint velocities the estimate stays within 1%, and the fallback fires on about a fifth of the ticks.

## What comes from where
| Quantity | Source | Drifts? |
|---|---|---|
| forward / sideways / vertical speed | legs | no (but wrong if the feet slip) |
| roll, pitch | IMU orientation, referenced to gravity | no |
| yaw | gyro z, integrated | yes |
| x, y position | body velocity rotated to world and integrated | yes |
| body height z | stance feet, rotated to world, plus the foot radius | no |

Yaw and position are dead reckoning, so both drift without bound. That is expected: Day 16 (SLAM) gives a
map-referenced pose that corrects them. The node publishes rough covariances that say so, with position
much less trusted than velocity.

The height estimate can be checked against ground truth right away: for the 0.26 m stand it gives 0.280 m,
and Gazebo reports 0.27999948 m.

## IMU in the simulator
A massless `imu_link` sits 5 cm above the trunk centre and carries a Gazebo IMU sensor publishing on
`/imu` at 100 Hz, with noise roughly of a decent MEMS part (gyro 0.002 rad/s, accelerometer 0.017 m/s^2).
The IMU needs the `gz-sim-imu-system` plugin, which the stock `empty.sdf` does not necessarily load, so the
package now ships its own world: `worlds/flat.sdf`, which is `empty.sdf` plus that plugin and a ground plane
with the same friction the feet expect. The launch file uses it by default.

**The world is now called `flat`, not `empty`**, so the ground-truth pose topic is
`/world/flat/pose/info`.

## Run
    bash ~/robodog_ws/killsim.sh
    bash ~/robodog_ws/simstart.sh            # terminal 1
    ros2 run robo_dog odom                    # terminal 2
    ros2 run robo_dog walk                    # terminal 3
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}}"   # terminal 4

`ros2 topic echo /odom --field pose.pose.position` shows the estimated position, and
`ros2 run tf2_tools view_frames` now shows odom -> base_link above the robot's own frames.

## Measuring slip honestly
Leg odometry assumes the feet do not slip, so it reports how far the LEGS went, while Gazebo's pose reports
how far the BODY actually went. The difference is the slip, with no need to estimate the commanded distance:

    slip = 1 - (ground truth distance) / (odometry distance)

This settles the open question from Day 8, where the forward stage reached 64% of the distance I estimated
while Day 7 measured 92% for the same gait, since the Day 8 figure depended on guessing how long
`ros2 topic pub` really published for.

## What we checked (103 tests)
- Standing still reads exactly zero velocity with all four feet in stance.
- The body-height estimate matches the commanded stand height to 1e-9 m.
- The Jacobian matches a finite difference of the foot position.
- A slip-free trot returns the commanded velocity to within 1 mm/s, for five different commands
  including turning and sideways motion.
- The crawl returns its own known speed.
- Stance sets are 2 or 4 legs for the trot and 3 or 4 for the crawl, as each gait requires.
- Dropping the vertical-speed test loses 22% of the speed, and the fallback picks the lowest foot.
- A body spinning on the spot with planted feet reads as zero linear velocity (the w x p term).
- Quaternion and RPY conversions round-trip.

## Interview questions
1. Derive the leg-odometry equation. What assumption does it make, and when does it break?
2. Why is the w x p term needed? What does it do when the dog turns on the spot?
3. How do you decide which feet are in contact without contact sensors? Why is foot height alone not enough?
4. Which parts of a leg-odometry pose drift and which do not? Why?
5. Why take roll and pitch from an IMU but not yaw?
6. What is the odom frame, how does it differ from map, and which one is allowed to jump?
7. How would you fuse leg odometry with the IMU properly, and what would an EKF add?
8. How would you detect that a foot is slipping?

## Result in the simulator
Measured AFTER the simulation-clock fix of Day 10, which had to come first for any of this to mean anything.
Command: 0.08 m/s forward for 60 s of wall time, with the real-time factor at 0.83.

| | Distance |
|---|---|
| Commanded (59 s wall x 0.83 x 0.08 m/s) | 3.92 m |
| Odometry: how far the LEGS travelled | 3.65 m |
| Ground truth: how far the BODY went | 3.29 m |

    slip = 1 - 3.294/3.652 = 9.8%
    odometry / commanded = 93%   (the remainder is the acceleration ramp in and out)

Mid-run the odometry read 0.079 m/s against a commanded 0.080, so velocity tracking is good.
The body-height estimate read 0.180 m crouched and 0.280 m standing, both matching ground truth.
The stance set alternated between FL+RR and FR+RL as a trot requires, and read all four legs when standing.

The ordering commanded >= legs >= body is the sanity check that matters, since a body cannot travel further
than its legs pushed it. Before the clock fix the same measurement gave body 1.34 m against 0.86 m of leg
travel from the cycle count, which is impossible; that contradiction is what exposed the clock bug. Do not
trust a slip figure without checking this ordering.

## Still open
- The yaw estimate wanders between +22 and -9 degrees on a straight-line command, while the real path stays
  nearly straight (y reached 0.20 m against x of 1.32 m). Integrated gyro picking up the trot's rocking.
- The integrated path length is twice the straight-line distance, so the estimator sees a lot of sideways
  motion. Some body sway is real in a trot, but instantaneous readings of -0.26 m/s sideways against a
  0.08 m/s forward command look too large to be entirely genuine.
Both are Day 11's problem (balance feedback).
