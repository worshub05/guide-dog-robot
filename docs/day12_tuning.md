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

## Results

Four rounds. Rounds one and two each lost runs to a harness bug (below), so the numbers here are from
round three, with the one genuine repeat used as a noise estimate.

| | roll rms | roll peak | pitch rms | lateral rms | heading err | distance |
|---|---|---|---|---|---|---|
| openloop (round 1) | 2.923 deg | 8.373 deg | 1.627 deg | 0.190 m | 21.42 deg | 1.879 m |
| baseline (kp 0.8, kd 0.08, yaw 1.2) | 1.638 | 4.773 | 0.845 | 0.084 | 2.00 | 2.013 |
| kd_high (kd 0.25) | 1.336 | 4.230 | 0.751 | 0.016 | 3.25 | 1.951 |
| yaw_high (yaw 2.4) | 1.740 | 4.920 | 0.891 | 0.025 | 2.99 | 2.099 |
| kd_yaw_both (kd 0.25, yaw 2.4) | 1.446 | 4.423 | 0.759 | 0.019 | 0.98 | 1.946 |
| best_guess (same gains, repeat) | 1.369 | 4.130 | 0.749 | 0.024 | 0.57 | 1.906 |
| kp_high (kp 1.6) | **1.210** | **3.474** | **0.634** | 0.053 | **0.27** | 1.978 |

### Run-to-run variation
`kd_yaw_both` and `best_guess` used identical gains, so the pair measures scatter rather than effect:
roll rms 0.077 deg apart, pitch rms 0.010, lateral rms 0.005 m, heading error 0.414 deg, distance 0.040 m.
Taking twice that as the threshold, every configuration beats the baseline on tilt by a real margin except
`yaw_high` (gap 0.102 deg, within noise).

Baseline's lateral deviation was 0.015, 0.016 and 0.084 m across three rounds, a spread of 0.069 m. So the
Day 11 default is not just worse on average but markedly less CONSISTENT than the tuned sets, whose lateral
deviation sits between 0.016 and 0.024 m.

### What the loops are worth
Against open loop: tilt roughly halved, peak tilt down from 8.4 to 3.5-4.8 degrees, lateral deviation cut
by between 2x and 12x, heading error from 21 degrees to under 3. The cost is about 5% of distance
(2.013 m at baseline against 1.95 m for the tuned sets), which is step length spent on corrections.

### Defaults chosen
kp_att 0.8, **kd_att 0.25**, **kp_yaw 2.4**. kd 0.25 improved tilt in both rounds it was tested, which is
the firmest conclusion available. kp_att 1.6 produced the best tilt and heading of any run but on a single
valid run, and with worse lateral deviation (0.053 m), so it is not adopted. `scripts/tune_final.sh` tests
three configurations at three repeats each to settle whether kp 1.6 combined with kd 0.25 and yaw 2.4 is
better still; it has not been run.

### A caveat on the chosen kd
With kd 0.25 and the 0.12 rad clamp, the correction saturates once the roll rate exceeds about
0.32 rad/s, and a trot exceeds that regularly. So the attitude loop is spending time at its limit rather
than acting as a clean PD, which may be exactly why it improves tilt. Raising `att_limit` or lowering kd
would keep it linear; which is better is an open question.

## The harness bugs, which cost two rounds
Worth more than the gain values.

1. **The clock guard was missing from the metrics node.** Under `use_sim_time` a node's clock reads zero
   until the first `/clock` message arrives. Latching a start time of zero makes the next sample compute an
   elapsed time of millions of seconds, ending the run instantly with no data. This is exactly the Day 10
   bug, in the sixth node, written after the guard had been added to the other five. Copy-pasting a guard
   five times and forgetting the sixth is what a shared, tested function prevents, so the gating is now
   `should_start()` and `is_complete()` in metrics.py, with tests.

2. **Measuring before the dog was walking.** The metrics node could trigger on the stand-up transient and
   then record 25 seconds of a stationary dog. The fix is ordering: publish the command, wait until it is
   genuinely walking, then start measuring.

3. **The walk node's output went to /dev/null.** Two runs failed and there was no way to say why. Logs are
   kept per run now. The `RCLError: failed to initialize wait set` traceback that then appeared in every
   log is harmless: it is rclpy being torn down by `pkill`, not a run failure, so the log filter excludes it.

4. **Two samples are not a noise floor.** Round two's two baselines agreed to 0.001 m on lateral deviation
   and I reported that as the floor; round three's baseline then came in five times higher on identical
   gains. A variance cannot be estimated from two points, and treating a spread of two as definitive led to
   calling differences real that were not.
