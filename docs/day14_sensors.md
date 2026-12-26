# Day 14: Eyes and ears, and what the dog still cannot see

## Idea
A guide dog's job is to spot hazards for someone who cannot. So the interesting question about a sensor is
not its specification: it is the **blind zone**. How close to its own feet does the dog stop being able to
see, and which hazards is it physically incapable of detecting at all? Day 14 adds a depth camera and a
LiDAR, works out in metres what they miss, and then checks that claim against the simulator - which is
where most of the day actually went.

## Two sensors, two deliberately different places

**Depth camera on the HEAD.** The point of giving the dog a neck on Day 13 was so it could look around; a
fixed camera would have wasted it. More importantly, only a depth camera can see a DROP. A step down, an
unguarded stairwell or a kerb edge is the hazard that actually injures a blind handler, and it is a hole in
the floor: there is nothing there to reflect a beam back.

**2D LiDAR on the TRUNK.** SLAM (Day 17) wants a scan frame that stays put; a LiDAR on a panning head would
swing every time the dog glanced sideways, and the mapper would have to undo that motion. Mass at the trunk
centre also sits at x = 0, where it costs the stability margin nothing.

| | Mount | Height above floor | Mass | Rate |
|---|---|---|---|---|
| depth camera | muzzle tip, 15 deg down | 0.41 m | 0.06 kg | 15 Hz, 320x240 |
| 2D LiDAR | trunk, on a mast | 0.50 m | 0.25 kg | 10 Hz, 360 rays, 10 m |
| IMU (Day 9) | trunk | - | - | 100 Hz |

## Both mounts had to move, because the dog was looking at itself
The first simulator check found two self-occlusions. Neither was visible from the URDF; both needed the
sensor data.

**The camera was looking at its own muzzle.** It read 0.051 m - its near clip plane - across the lower
frame, because the muzzle stuck out 6.5 cm in front of it and only 2.8 cm below. A ray 45 degrees below
horizontal drops 6.5 cm over 6.5 cm, so it landed on the snout. The camera now sits AT the muzzle tip, with
no part of the dog in front of it.

**The LiDAR was looking at its own neck,** returning 0.210 m across 30 of 360 rays centred on straight
ahead: a 30 degree blind wedge in the single most important direction. Its plane at 0.38 m clipped the top
of the neck at 0.385 m. Raising it onto a mast at 0.50 m cleared the head's collision box at 0.455 m.

**Then it was looking at its own ears** - 6 rays at 0.281 m, bearing +/-9.5 degrees. The ears have no
collision geometry, and I had assumed that made them invisible to a LiDAR. It does not: **a gpu_lidar
renders against the VISUAL scene, not the collision scene.** Lowering the ears from z 0.10 to 0.07 put
their tops at 0.201 m, clearing the 0.22 m plane by 19 mm, and the scan finally came back clean.

Raising the LiDAR cost 12 cm of low-obstacle blindness, from 0.38 m to 0.50 m. Worth it: a 30 degree blind
wedge dead ahead is far worse, and the camera is the obstacle sensor anyway.

## What the dog cannot see

### The camera's near blind zone: 0.41 m
With the camera 0.41 m up, a 60 degree vertical field of view and a 15 degree downward tilt, the bottom ray
meets the floor **0.41 m ahead**. Nearer than that, the dog is blind to the floor and to anything on it.
The tilt is a design choice and this is what it buys:

| Downward tilt | Floor visible from |
|---|---|
| 0 deg | 0.71 m |
| 10 deg | 0.49 m |
| **15 deg (chosen)** | **0.41 m** |
| 20 deg | 0.34 m |

Tilting further shrinks the blind zone but throws away the distance view, since the top ray drops below the
horizon. 15 degrees keeps the horizon in frame while the neck handles the rest: tilted fully down the near
edge reaches **under the dog's own chin**, fully up it pushes out to **2.19 m**. The dog can see anywhere
from its feet to the far wall, just not all at once, which is also true of a real dog.

### The LiDAR's blind zone: everything under 0.50 m, at every distance
A 2D LiDAR is a plane. Anything shorter than the plane is invisible at any range, so the dog cannot see a
shoe, a cable, a low stool or a cat with it. And a drop is invisible at any range, because a scan can only
report what reflects back TO the plane. This is not a limitation of this LiDAR; it is what scanning in a
plane means. It is why the camera is the safety sensor and the LiDAR only the mapping sensor, and why
Day 29's hazard detection will be built on depth rather than on scan.

### Can it stop in time?
Combining the blind zone with the walk node's 0.5 s command timeout and 0.15 m/s^2 deceleration limit:

| Speed | Stopping distance |
|---|---|
| 0.08 m/s (current) | 0.061 m |
| 0.15 m/s | 0.150 m |
| 0.30 m/s | 0.450 m |

At 0.08 m/s the dog stops in 6 cm inside a 41 cm blind zone: a factor of seven in hand. The fastest speed
at which it could still stop within sight of the floor is **0.29 m/s**, nearly four times what it walks at
now. So sight is not the limit; the gait is. That holds only while the dog is alone - a handler a metre
behind needs warning too, which is Day 23's problem.

## Validated against the simulator
`scripts/check_sensors.py` samples one depth image and one scan and compares them with the geometry above.
Standing on an empty floor:

| Row | Angle below horizon | Measured | Predicted |
|---|---|---|---|
| centre | 15.1 deg | 1.570 m | 1.570 m |
| three-quarters down | 31.2 deg | 0.756 m | 0.759 m |
| bottom | 44.1 deg | 0.513 m | 0.515 m |
| top | 14 deg above | nothing | nothing |

Scan: nothing in range, which is correct for an empty floor and confirms no self-occlusion.

Getting that agreement needed three corrections to the CHECK, not to the design:

1. **Gazebo's depth image is Z-depth, not range.** It reports distance along the optical axis, so a floor
   hit reads `height * cos(a - tilt) / sin(a)`, not `height / sin(a)`. The giveaway was the bottom row
   reading 0.388 m while the camera was 0.41 m up: a Euclidean range to the floor can never be shorter
   than the camera's own height, but a Z-depth can.
2. **The dog was crouched.** It spawns with its feet 0.16 m below the hips, so the trunk sits at 0.18 m
   rather than 0.28 m and every reading looked 25% short. The script now takes the body height from
   `/odom`, which measures it from the stance feet, so it is right either way and says which it saw.
3. **Rows map to angles by atan, not linearly.** A camera projects onto a flat plane, so row r sits at
   `atan((r - centre) / f)` below the axis, with `f = (height/2) / tan(vfov/2)`. The linear approximation
   was 4% out three-quarters of the way down the frame. That error would have quietly corrupted every
   depth-to-geometry calculation from Day 29 on.

## The mass budget from Day 13, spent
Day 13 measured that about 0.1 kg could go on the head before the crawl's stability margin fell below
12 mm. The camera cost 0.06 kg of it; the LiDAR went on the trunk precisely because 0.25 kg on the head
would have blown the budget three times over.

| | Total mass | Centre of mass, x | Worst crawl margin |
|---|---|---|---|
| Day 1 (no head) | 12.40 kg | -22.1 mm | 3.1 mm |
| Day 13 (head) | 12.40 kg | +3.9 mm | 13.9 mm |
| **Day 14 (+ sensors)** | **12.40 kg** | **+6.0 mm** | **12.7 mm** |

The trunk gives up another 0.31 kg (4.61 to 4.30) so the total stays at 12.40 kg and the Day 12 and 13
metrics remain comparable. The head is now nearly full: about 0.03 kg more fits before the margin breaches
12 mm.

## The simulator needs a rendering system
Cameras and LiDAR in Gazebo are RENDERED, so `worlds/flat.sdf` now loads `gz-sim-sensors-system`. Day 9
deliberately left it out because the IMU does not need it. The feared cost did not materialise: the LiDAR
arrives at about 9.8 Hz against a configured 10, so the real-time factor is near 1.0 and software rendering
on WSL is coping.

## What we checked (159 tests)
- The sensors sit where the URDF puts them: camera 0.41 m up, LiDAR 0.50 m.
- The camera's near blind zone is 0.41 m and its far view is the horizon.
- Tilting down shrinks the blind zone monotonically; a steep tilt loses the horizon.
- The neck sweeps the near edge from under the chin to 2.19 m.
- The neck tilt limits are the right way round (negative looks up).
- A 2D LiDAR is blind to anything shorter than its own height, at every distance.
- Stopping distance grows faster than speed; the safe ceiling is 0.29 m/s against 0.08 in use.
- `max_safe_speed` and `stopping_distance` are consistent inverses.
- The sensors keep total mass at 12.40 kg and the margin at 12.7 mm, above the 12 mm target.
- Only about 0.03 kg of head payload remains.

## Limits
Nothing yet READS these sensors for meaning: Day 14 mounts them, works out their geometry and proves the
geometry is right. Turning depth into "there is a step down 0.6 m ahead" is Day 29. The blind-zone figures
assume flat ground and a level body; the attitude feedback of Day 11 holds pitch to about 0.6 degrees rms,
which moves the near edge by roughly 1 cm. Small, but not zero.

## Interview questions
1. Why can a 2D LiDAR never detect a step down, however good it is?
2. Work out a camera's near blind zone from its height, tilt and field of view.
3. Why mount the camera on the head but the LiDAR on the body?
4. What does a depth image actually contain, and how does Z-depth differ from range? How would you tell
   which one you had been given?
5. How do pixel rows map to angles, and where does a linear approximation break down?
6. Why does a gpu_lidar see geometry that has no collision model? What follows for sensor placement?
7. What decides a safe walking speed: sensor range, field of view, or the control loop? Show the sum.
