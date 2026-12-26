# Day 13: Giving it a dog's body, and what that did to the balance

## Idea
The dog has been four legs under an orange box. Day 13 gives it a tapered trunk, a neck with pan and tilt
joints, a head with a muzzle and ears, and a tail. All of it is built from boxes and cylinders, so the
geometry is original and there is no mesh to license. The neck matters beyond looks: Day 14 puts the camera
on the head, and a guide dog that cannot turn its head cannot look where it is going.

But the real content of the day is what the extra mass did, which was not what was expected.

## The mass had to be rebalanced
The head, neck, muzzle, ears and tail weigh 1.39 kg between them. Rather than let the dog get heavier, the
trunk gives up exactly that: 6.00 kg becomes 4.61 kg, so the total stays 12.40 kg and nothing about the
gaits' inertia changes. A test asserts the total.

| Part | Mass | Position in the trunk frame |
|---|---|---|
| neck | 0.40 kg | (0.23, 0, 0.07) |
| head | 0.70 kg | (0.31, 0, 0.13) |
| muzzle | 0.10 kg | (0.38, 0, 0.11) |
| ears | 0.02 kg each | (0.29, +/-0.045, 0.20) |
| tail | 0.15 kg | (-0.24, 0, 0.08) |

## The finding: Day 6's stability margin was wrong
Day 6 computed the crawl's support margin from the TRUNK CENTRE, assuming the centre of mass sits there.
It does not. At the neutral stand each thigh leans backward while its calf comes forward, so every leg puts
its mass behind its own hip. Summed over twelve leg links, the dog sat **22.1 mm behind the trunk centre**.

Feeding that into the same margin calculation:

| Centre of mass | Worst crawl margin |
|---|---|
| assumed at the trunk centre (Day 6) | 16.2 mm |
| **the real figure before the head** | **3.1 mm** |
| the real figure with the head | 13.9 mm |

So Day 6's claim that body sway gives a comfortable 16 mm margin was overstated by five times. The crawl
did not fall over, but it was walking on a 3 mm margin while a note in `docs/` said 16. The number was not
wrong because of a coding error; it was wrong because of an unexamined assumption, which is harder to spot.

The head fixes it. Head, neck and muzzle pull the centre of mass forward by 26 mm, landing at 3.9 mm in
front of the trunk centre and restoring the margin to 13.9 mm. The head is ballast that happens to be
shaped like a head.

### Centred, not forward
The obvious wrong lesson is "forward is good". It is not. The support polygon is symmetric front to back,
so the margin peaks with the centre of mass exactly centred and falls away equally in both directions:
+10 mm and -10 mm both give 10.27 mm, and +/-40 mm both tip the dog over. The head helps because it moves
the mass TOWARDS the centre. A heavier head would overshoot and make things worse again. There is a test
for this, because it is the kind of thing that gets misremembered.

### A budget for tomorrow's sensors
Mass added at the head moves the centre of mass forward by (mass x 0.31 / 12.4) metres:

| Extra mass on the head | Centre of mass | Worst margin |
|---|---|---|
| 0 | +3.9 mm | 13.9 mm |
| 0.10 kg | +6.4 mm | 12.4 mm |
| 0.20 kg | +8.9 mm | 10.9 mm |
| 0.40 kg | +13.9 mm | 7.9 mm |

Day 14 adds a depth camera and a LiDAR to this head. **The payload budget is roughly 0.1 kg** before the
margin drops below 12 mm. Beyond that the tail has to get heavier to compensate, which is what a real
quadruped designer would do and is the reason tails exist on robots that do not need to wag them.

## The neck is its own controller, deliberately
Two new joints means fourteen. Every gait node publishes exactly twelve numbers on
`/leg_controller/commands`, so putting the neck in that group would have broken `stand`, `crawl`, `trot`,
`walk` and `body_demo` simultaneously. Instead `head_controller` takes two numbers, `[pan, tilt]` in
radians, and the leg group is untouched.

    ros2 topic pub --once /head_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.8, 0.0]}"
    ros2 topic pub --once /head_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.5]}"
    ros2 topic pub --once /head_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0]}"

Positive pan turns the head left, positive tilt looks down. Limits: pan +/-1.2 rad, tilt -0.6 to +0.8 rad.

## Run
    bash ~/robodog_ws/killsim.sh
    bash ~/robodog_ws/simstart.sh
Then look at it, move the head with the commands above, and re-run the Day 12 metrics to confirm the
gaits are unaffected by the rebalanced mass:

    ros2 run robo_dog odom                                          # terminal 2
    ros2 run robo_dog walk                                          # terminal 3
    ros2 run robo_dog metrics --ros-args -p label:=dogbody -p duration:=25.0   # terminal 4

The Day 12 tuned baseline was roll rms about 1.37 deg and lateral rms about 0.024 m. Total mass and
inertia are unchanged, so these should land in the same place. If they do not, the rebalanced trunk mass
has changed the dynamics more than intended, and that is worth knowing.

## What we checked (146 tests)
- Total mass is 12.40 kg with and without the head; the head parts weigh exactly 1.39 kg.
- There is a mass entry for all twelve leg links.
- The dog was 22.1 mm rear-biased before the head, and 3.9 mm forward after: both pinned to constants.
- The dog is left-right symmetric at every stand height.
- Day 6's assumed margin is 16.2 mm and the real pre-head one is under 5 mm, but still positive.
- The head restores the margin to 13.9 mm, and the default argument gives the honest number.
- The margin peaks at a CENTRED centre of mass and is symmetric about it.
- The head sensor payload budget: 0.1 kg is affordable, 0.4 kg is not.

## Limits
The centre of mass is computed at the neutral stand with the head centred. Turning the head moves it
sideways, which the crawl's margin does not yet account for: panning the head fully to one side shifts the
mass about 0.84 kg x sin(1.2) / 12.4 = 6 mm sideways. That is within the current margin, but a dog that
looks hard left while crawling is less stable than one looking ahead, and nothing in the code knows that yet.

## Interview questions
1. Why does a standing quadruped's centre of mass sit behind its trunk centre?
2. Day 6 reported a 16 mm stability margin and the real one was 3 mm. What kind of error was that, and how
   would you catch that class of error in general?
3. Why is a centred centre of mass better than a forward one, given a symmetric support polygon?
4. How much mass can go on the head, and what would you do if the sensors weighed more?
5. Why give the neck its own controller instead of adding it to the leg group?
6. What does turning the head do to static stability, and how would you account for it?
7. Why keep the collision geometry simple while the visual geometry is detailed?

## Result: the dog walks BETTER with a head on

Measured with the Day 12 tuned gains, against the two Day 12 runs that used the same gains
(`kd_yaw_both` and `best_guess`), whose spread gives the noise floor.

| | Day 12, mean of two | with the dog body | verdict |
|---|---|---|---|
| roll rms | 1.408 deg | **1.115 deg** | 3.8x the spread: real |
| pitch rms | 0.754 deg | **0.639 deg** | 11x the spread: real |
| gyro rms | 27.6 deg/s | 25.5 deg/s | real |
| lateral rms | 0.022 m | 0.020 m | within noise |
| heading error | 0.777 deg | 1.546 deg | marginal (1.9x) |
| distance | 1.926 m | 1.854 m | marginal (1.8x), slightly less |

Tilt improved by about a fifth, which was not the aim of the day.

### Why: rotational inertia
Total mass is unchanged, but 1.39 kg moved from the trunk centre out to the head and tail, which raises
the moments of inertia about the trunk origin:

| Axis | Before | After | Change |
|---|---|---|---|
| Ixx (roll) | 0.1818 | 0.1955 | +8% |
| Iyy (pitch) | 0.3643 | 0.4790 | **+31%** |
| Izz (yaw) | 0.3833 | 0.4768 | +24% |

The same disturbance torque now produces less angular acceleration, so the body is harder to rock. Pitch
inertia rose most and pitch rms improved most, which is consistent. Distance fell slightly, which also
fits: a heavier-to-turn body is a little harder to steer and the legs spend marginally more work on it.

### The caveat
The centre of mass also rose 12.1 mm, because the head sits high. Higher rotational inertia damps
oscillation; a higher centre of mass makes TIPPING easier. The two pull against each other, and this
measurement only says that damping won for the small disturbances a flat-ground trot produces. On a slope,
a step or a shove the balance could go the other way, and nothing here tests that.

### What this means for the project
A quadruped's body shape is not cosmetic. Where the mass sits decides both the static stability margin
(the centre-of-mass finding above) and the dynamic response (the inertia finding here), and the two want
different things: centred mass for margin, spread-out mass for damping, low mass for tipping resistance.
The head happens to be a reasonable compromise. That is worth saying in an interview far more than
"I made it look like a dog".
