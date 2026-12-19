# Day 8: Driving the dog with /cmd_vel

## Idea
Until now every gait was a fixed script. Day 8 makes the trot obey a velocity command, the standard ROS
interface for mobile robots (`geometry_msgs/Twist` on `/cmd_vel`). Navigation (Nav2, Day 17) will send exactly
this, so from now on the dog can be driven by any ROS tool: a keyboard, a joystick or a planner.

## From velocity to foot steps
While a foot is on the ground it must move BACKWARD relative to the body at the speed the ground moves
under the body. For a leg at body position (x, y) and a command (vx, vy, wz):

    ground velocity under the leg = -(v + wz x r),   wz x r = (-wz*y, wz*x)
    stance travel:  Sx = (vx - wz*y) * duty * T      Sy = (vy + wz*x) * duty * T

So a straight walk gives every leg the same step, and a left turn gives the left legs shorter steps than the
right legs (the right side is the outside of the turn and covers more ground). Day 5's foot path is linear in
the step length, so the path for (Sx, Sy) is the unit path scaled in x and in y. A straight command reproduces
the Day 7 trot exactly (tested, difference below 1e-9 rad).

## Safe handling of commands
- **Clamp** each axis (0.10 m/s forward, 0.05 m/s sideways, 0.5 rad/s turn), then scale the three together
  if any foot would travel further than 8 cm (the range checked against the joint limits). Direction is kept.
- **Acceleration limit** (0.15 m/s^2, 0.8 rad/s^2) so the feet never see a jump.
- **Lift envelope**: the foot lift fades in over about half a second when a command arrives and out when it stops,
  and the dog returns exactly to the neutral stand.
- **Timeout**: with no command for 0.5 s the dog stops by itself (a dead-man rule: if the sender crashes,
  the dog does not keep walking).

## Run
    bash ~/robodog_ws/killsim.sh
    bash ~/robodog_ws/simstart.sh                  # terminal 1
    ros2 run robo_dog walk                          # terminal 2
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}}"      # terminal 3
Stop the publisher with Ctrl+C and the dog stops within about a second.

## What we checked (85 tests)
- Zero command is exactly the neutral stand at any phase.
- Straight walk equals the Day 7 trot; forward steps are equal on all legs.
- A left turn shortens the left steps; pure rotation matches the formula.
- Every allowed command is reachable and stays inside the joint limits (75 command combinations, 20 phases each).
- An offline replay of the control loop (forward, turn, sideways, reverse, stop) had at most 0.03 rad
  of joint change per 10 ms and returned to the neutral stand exactly.

## Limits
This is open loop: the real distance depends on foot slip (Day 7 found about 92% at a 1.2 s cycle).
Day 9 adds an IMU and leg odometry to measure how far it actually went.

## Interview questions
1. What does a Twist message contain, and what are the frame and units?
2. Why does a leg's step depend on its position when the dog turns? Derive the formula.
3. What is a command timeout and why is it a safety feature?
4. Why limit acceleration instead of passing commands straight to the feet?
5. How would Nav2 use this interface, and what would it still need from the dog?
6. What is the difference between commanded and actual velocity, and how would you measure it?

## Result in the simulator
Four stages driven by /cmd_vel, pose read from Gazebo before and after each.

| Stage | Moved | Direction error | Share of commanded |
|---|---|---|---|
| Forward 0.08 m/s, 8 s | 0.381 m | 2 deg | 64% |
| Turn left 0.4 rad/s, 6 s | 108.7 deg | - | 86% |
| Sideways 0.04 m/s, 6 s | 0.110 m | 11 deg | 50% |
| Reverse -0.06 m/s, 6 s | 0.145 m | 2 deg | 44% |

The sideways and reverse stages ran at a body yaw of about 110 deg and moved along the dog's OWN left and
backward axes, not the world axes, which is what validates the per-leg step formula and the body frame.
Turning in place drifted 0.10 m from the start point, expected for a trot.

Commanded distance assumes `timeout N ros2 topic pub` publishes for about N-1 s (startup) plus the node's
0.5 s command timeout.

Open question: the forward stage reached 64%, but Day 7 measured 92% for the same gait at the same 1.2 s cycle
with a 6 cm step (here 6.2 cm). Candidate causes, none confirmed: the Day 7 ramp flattering its own figure,
a different Gazebo real-time factor between runs, or an arithmetic error in one commanded-distance estimate.
Day 9 (odometry) measures actual body velocity directly and should settle it.
