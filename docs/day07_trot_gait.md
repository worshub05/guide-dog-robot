# Day 7: The trot gait

## Idea
The crawl lifts one foot at a time and is slow (about 1 cm/s). The trot moves diagonal pairs together:
front-left with rear-right, then front-right with rear-left, half a cycle apart. Same foot paths as Day 5,
just a different timing. With a duty of 0.65, each pair is on the ground 65% of the cycle, and all four
feet are down together for 15% of the cycle, twice per cycle.

## Why it is harder: dynamic stability
During a two-foot phase the dog stands on a single diagonal line. The centre of mass is right above that
line, so no body shift can place it inside a support polygon (the margin would be zero at best). The trot
is **dynamically stable**: it works because each two-foot phase is short, and the next landing catches the
body before it tips. The crawl is **statically stable**: it would stay up if it froze at any moment.

## Tilt estimate
`roll_estimate(cycle_time)` models the body as a rigid body pivoting on the diagonal, with a small
centre-of-mass error e (6 mm assumed):

    acceleration = g * e / (h^2 + k^2)        tilt = 0.5 * acceleration * T2^2

where T2 = (1 - duty) * cycle_time is the length of one two-foot phase. At a 1 s cycle that is about
2.6 degrees; at 2 s it is four times larger, because tilt grows with the square of the time. This is
why a trot must be fast, and why slowing the cycle is the wrong fix if the dog rocks: shorten the step
instead. The numbers are rough (the real controller is stiff, so the true tilt should be smaller), but the
scaling is the point. Day 10 will add IMU feedback to correct the tilt actively.

## Run
    killsim
    bash ~/robodog_ws/simstart.sh          # terminal 1
    ros2 run robo_dog trot                  # terminal 2 (not with stand, body_demo or crawl)

Defaults: 6 cm step, 4 cm lift, 1 s cycle (about 9 cm/s), 10 full cycles, ramp 2 cycles in and out.

## What we checked (74 tests in total)
- Diagonal legs move together; the pairs are half a cycle apart.
- A full diagonal pair is on the ground at every moment; never fewer than two feet.
- Four-foot overlap is 2 * (duty - 0.5) = 30% of the cycle.
- Ramp 0 reproduces the neutral stand; the cycle is periodic; joints stay in limits.
- Joint speed stays under 4 rad/s at a 1 s cycle; the tilt estimate scales with cycle time.

## If it misbehaves in the simulator
- Rocks side to side: lower `step_height` (less leg mass moving) or shorten `step_length`.
- Feet slip: shorten the step, or raise foot friction in the URDF.
- Joints lag (the dog looks mushy): lengthen `cycle_time` a little, e.g. 1.2 s.
- Falls: fall back to the crawl; the trot needs the Day 10 balance feedback.

## Interview questions
1. What is the difference between static and dynamic stability? Which gaits use each?
2. Why can't a body shift make a two-foot diagonal stance statically stable?
3. What does duty factor mean, and what does it change between crawl and trot?
4. Why does the tilt estimate grow with the square of the phase time?
5. Why are diagonal legs paired, rather than legs on the same side?
6. What would feedback (IMU roll and pitch) add to an open-loop trot?
