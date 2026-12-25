# Day 12: Measuring a walk, and tuning the balance gains

## Why this comes before anything else
Day 11 closed two feedback loops whose gains came from a crude model of the body, not from the robot.
Until they are measured they are guesses, and every later day builds on them. Tuning needs a number that
says "this walk was better than that one", measured identically every time, which means building the
measurement before the tuning.

This also fixes the problem that caused the mess on Days 7 and 8, where distances were compared against my
arithmetic about how long a publisher had been running. Nothing here depends on that: the metrics node
reads the topics the dog already publishes and reports what happened.

## The metrics
| Metric | What it tells you | From |
|---|---|---|
| roll / pitch, rms and peak | how level the trunk stayed | /imu orientation |
| gyro rms | how much the body was swinging about | /imu angular velocity |
| lateral deviation, rms and peak | whether it walked STRAIGHT | /odom path |
| heading error | where it ended up pointing | /odom yaw |
| distance, path, speed | whether the corrections cost anything | /odom path |

Lower is better for everything except distance and speed. Tuning is the search for gains that cut tilt and
sideways deviation without costing distance.

**Lateral deviation is the metric that matters most**, and it is the one that forward distance hides. A dog
that veers 45 degrees still reports a healthy forward distance; measured perpendicular to the line it was
asked to walk, it is 0.6 m off per metre travelled. The Day 11 run drifted to y = 0.20 m over x = 1.32 m
and the only reason that was visible was that someone happened to read the y value.

Each run is measured against the heading the dog had when THAT run began, not the world x-axis, because the
sweep walks several runs back to back and the dog does not return to its start. Getting this wrong would
make every run after the first look like a catastrophic veer. There is a test for it.

## The sweep
`scripts/tune_balance.sh` starts and stops the walk node once per gain set, leaving the simulator up, and
tabulates the result. Eight runs:

| Label | What it isolates |
|---|---|
| openloop | both loops off: the Day 8 baseline everything else is measured against |
| att_only | attitude loop alone, so the heading loop's contribution can be separated |
| baseline | the Day 11 guesses: kp_att 0.8, kd_att 0.08, kp_yaw 1.2 |
| kp_low / kp_high | attitude stiffness halved and doubled |
| kd_zero / kd_high | the gyro term removed and tripled |
| yaw_high | heading gain doubled |

Reading the table: `openloop` to `att_only` shows what levelling the body buys. `att_only` to `baseline`
shows what the heading loop buys. The kp and kd rows say whether the Day 11 guesses were near a good spot
or miles from one. If `kd_zero` oscillates and `kd_high` is sluggish, the damping is about right.

## Run
    bash ~/robodog_ws/killsim.sh
    bash ~/robodog_ws/simstart.sh                 # terminal 1
    ros2 run robo_dog odom                         # terminal 2
    cd ~/robodog_ws/src/robo_dog
    bash scripts/tune_balance.sh                   # terminal 3, about 8 minutes

Or a single measured run, with the walk node started by hand:

    ros2 run robo_dog metrics --ros-args -p label:=mine -p duration:=25.0 -p csv:=/tmp/runs.csv

## What we checked (133 tests)
- Running statistics (mean, rms, peak, span) against hand-computed values, and safe when empty.
- Peak catches the negative side, which matters for a quantity that swings both ways.
- Path length and straight-line distance, including degenerate single-point input.
- A straight walk has zero lateral deviation; a 45-degree veer shows up as 0.7 m peak.
- Lateral deviation respects the commanded heading: walking north is perfect if north was asked for.
- A run is measured against the heading it started with, so back-to-back runs are comparable.
- The summary has every key, sane units, and round-trips through CSV.

## Limits
These metrics describe flat-ground straight-line walking. They say nothing about turning accuracy, which
needs its own scenario, nor about energy, which would need joint effort that the position-controlled setup
does not report. Both are worth adding when there is a reason to care.

## Interview questions
1. Why build the measurement before doing the tuning?
2. Why is lateral deviation a better measure of straightness than final heading error?
3. Why must each run in a sweep be measured against its own starting heading?
4. What does the derivative term's absence look like in the data, and what does too much of it look like?
5. Why isolate the two loops (att_only) rather than only testing them together?
6. What would you measure to compare energy efficiency, and what does this setup not let you measure?
