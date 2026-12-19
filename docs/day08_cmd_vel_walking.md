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
