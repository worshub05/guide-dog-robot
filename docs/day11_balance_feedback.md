# Day 11: Balance and heading feedback

## Idea
Days 1 to 10 were open loop: the dog was told what to do and never checked what happened. Day 9 gave it an
IMU but only used it to measure. Day 11 closes two loops over that IMU, so the dog reacts to its own state.

## Loop 1: attitude
The trunk should be level on flat ground, so measured roll and pitch are themselves the error. The
correction is a commanded body tilt fed back into the body-pose control of Day 4:

    commanded tilt = -(kp * measured angle + kd * measured angular rate)

The rate term comes straight from the gyro rather than from differentiating the angle, so it carries no
numerical noise. Both axes are clamped to 0.12 rad (about 7 degrees) and rate limited to 1.5 rad/s.

### The sign, checked against the geometry
A commanded roll of +0.10 rad lengthens the LEFT legs (FL and RL go from 0.2668 m to 0.2727 m) and shortens
the right ones. Positive roll about x puts the left side up and the right side down, so a trunk that has
really rolled by +e needs its RIGHT legs extended to push that side back up, which is a commanded roll
of -e. The correction is therefore the negative of the measurement. A test pins this down, because a sign
error here would make the dog drive itself over instead of catching itself, and would look like a tuning
problem rather than a sign problem.

## Loop 2: heading
Yaw is dead reckoning and drifts, so there is no absolute heading to hold. What the dog can do is hold the
heading it was TOLD to have: integrate the commanded turn rate into a reference, compare it with the
integrated gyro, and turn the error into a small turn-rate correction added to the command.

    heading_ref += commanded wz * dt
    error = wrap(heading_ref - measured heading), clamped to 0.5 rad
    correction = clamp(kp * error) , ignored under a 0.02 rad deadband

The clamp is anti-windup: if the dog cannot turn as fast as asked, the error stops growing instead of
saving up a correction it will later dump all at once. The reference is then pulled back to the measurement
plus the clamped error, which keeps the two from separating for good. This fixes a dog that walks straight
but veers; it cannot fix the drift of the yaw estimate, which needs a map reference (Day 17).

## What proportional control cannot do
Neither loop has an integral term, so a CONSTANT disturbance leaves a constant residual. In a crude model
of the trunk, a starting tilt of 6.9 degrees settles to 2.9 degrees rather than zero, and a steady veer that
would reach 92 degrees in 20 seconds is held to 4.2 degrees. An integral term would remove both residuals,
at the price of windup and of the legs slowly adopting a strange posture to chase a disturbance that may
just be a sloping floor. PD with a residual is the normal choice here; Day 12 tunes it.

## Run
    bash ~/robodog_ws/killsim.sh
    bash ~/robodog_ws/simstart.sh                # terminal 1
    ros2 run robo_dog odom                        # terminal 2
    ros2 run robo_dog walk                        # terminal 3
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}}"   # terminal 4

The walk node now logs the measured tilt, the correction it applied, and the heading error, so the loops can
be watched working. To compare against the old behaviour:

    ros2 run robo_dog walk --ros-args -p balance:=false -p heading_hold:=false

## What we checked (120 tests)
- A level body asks for no correction, and the correction opposes the measured tilt on both axes.
- Tipping faster asks for a harder push (the gyro term).
- The correction is clamped and grows monotonically with the error until it clamps.
- The heading loop has the right sign, respects its deadband and clamp, and takes the short way round
  (an error of 350 degrees is treated as 10 degrees the other way).
- A commanded roll of +0.10 extends the left legs and shortens the right ones: the sign test above.
- Zero tilt reproduces the Day 8 open-loop gait exactly.
- Every allowed command stays reachable and inside the joint limits with the LARGEST correction applied,
  across 180 command-and-tilt combinations at 20 phases each.
- In a crude plant model the attitude loop converges rather than oscillating, for three plant gains.

## Limits
The gains are starting points from a rough model, not measured. The plant model used to check stability is
deliberately simple and should not be trusted beyond "this does not obviously blow up". Day 12 tunes against
the simulator, which is the only honest way to set them.

## Interview questions
1. Why take the derivative term from the gyro instead of differentiating the angle?
2. Derive the sign of the attitude correction from the leg geometry.
3. What residual does proportional control leave against a constant disturbance, and why?
4. What is integral windup, and what does the clamp in the heading loop do about it?
5. Why can a heading loop hold a straight line but not fix yaw drift?
6. What would you add to make this a full balance controller, and what does a real quadruped use?
7. How would you tune these gains safely on real hardware?
