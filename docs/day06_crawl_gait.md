# Day 6: The crawl gait (the first steps)

## Idea
Day 5 gave each foot a path. Day 6 puts four of them together so the dog moves. In a crawl, only one foot is
in the air at a time (duty 0.75), so three feet are always on the ground. The swing order is RR, FR, RL, FL:
a "lateral sequence" (hind foot first, then the front foot on the same side, then the other side).

## The problem: the dog would tip
Static stability: the body's centre of mass, projected onto the ground, must stay inside the **support
polygon** (the triangle of the three planted feet). With the body centred, the centre of mass sits exactly
on the line between the two planted feet that are diagonal to the lifted one. Our check gives a margin of
0.7 mm: on the edge, so the dog would tip.

## The fix: sway the body away from the lifting foot
Before each lift, the trunk shifts AWAY from the foot that is about to swing:

    shift = - gain * (nominal position of the lifting foot) * weight(phase)

The weight is a smooth bump (sin^2) that starts 1/8 of a cycle before the foot lifts and lasts half a cycle.
With gain 0.35 the margin becomes 16 mm; the trunk moves at most 60 mm forward-back and 42 mm sideways.
This reuses Day 4's body pose control: the feet follow their Day 5 paths while the trunk shifts.

## Margin computation
`stability_margin(t, ...)`: take the feet that are on the ground (height below 2 mm), build their convex hull
(monotone chain), and return the smallest distance from the trunk centre to a hull edge. Positive = stable.
It assumes the centre of mass is at the trunk centre. The legs weigh 6.4 kg of 12.4 kg, so a swinging leg
moves the real centre of mass by roughly 6 mm: 16 mm leaves room for that.

## Starting and stopping safely
A `ramp` (0 to 1) scales every foot offset and the sway. Ramp 0 is exactly the neutral stand, so the walk
starts and ends from standing with no jerk, and stopping at any moment leaves three feet down with the body over them.

## Run
    killsim                                   # stop everything from earlier runs
    ros2 launch robo_dog sim.launch.py        # terminal 1
    ros2 run robo_dog crawl                   # terminal 2 (not together with `stand` or `body_demo`)

Default: 5 cm steps, 4 cm lift, 5 s per cycle (about 1.3 cm/s at full strength), 4 full cycles with 1 ramp cycle
in and out, 30 s in total. To measure how far it walked, read the body position before and after:

    gz topic -e -n 1 -t /world/empty/pose/info | grep -A 8 -m 1 'name: "robo_dog"'

## What we checked (64 tests in total)
- At most one foot is in the air at any time, and the swing order is RR, FR, RL, FL.
- Each foot is on the ground for 75% of the cycle.
- Without sway the margin is below 2 mm; with sway it is at least 12 mm at every phase.
- The margin stays positive while ramping in and out.
- Ramp 0 reproduces the neutral stand exactly; the cycle is periodic.
- Joints stay inside their limits; the largest joint change between 100 Hz commands is 0.01 rad.

## What could go wrong in the simulator (and what to tune)
- The feet slip and the dog barely advances: raise foot friction (mu in the URDF) or use a smaller step.
- The dog leans or tips on a lift: raise `sway_gain` (0.5 gives a 23 mm margin).
- Joints lag behind the commands: slow down with a larger `cycle_time`.

## Interview questions
1. What is static stability? What is the support polygon, and what is the stability margin?
2. Why does a crawl gait need body sway? What happens to the margin without it?
3. Which way must the body move when a foot lifts, and why?
4. What is a lateral-sequence walk, and why that order of legs?
5. What is the difference between static and dynamic stability? Which gaits rely on each?
6. How does a ramp make starting and stopping safe?
7. What assumptions does the margin calculation make about the centre of mass?
