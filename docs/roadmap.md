# robo_dog roadmap

A four-legged guide dog robot built from scratch in ROS 2 Jazzy and Gazebo Harmonic: URDF, kinematics,
gaits, state estimation, terrain handling, navigation and guiding behaviour, with every day's reasoning and
measurements written down.

## Why legs
Plain navigation does not need legs; a wheeled base does it faster, cheaper and with better battery life.
Legs earn their place on terrain a wheeled base cannot cross: kerbs, steps, stairs, uneven and sloped
ground. Phase B builds those skills and Day 26 makes the planner use them, so the robot routes over a kerb
that a wheeled robot would have to go around. Without that, the quadruped is decoration.

## Why a guide dog, not an obstacle avoider
A guide dog keeps a PERSON safe: someone about 60 cm wide, a metre behind, who cannot see the bollard the
robot just squeezed past. Phase E plans for the handler's body rather than the robot's, paces to the
handler, and refuses commands that would put them in danger.

---

## Done: Days 1 to 11 - locomotion from nothing

| Day | What |
|---|---|
| 1 | URDF: 12 joints, ros2_control, the dog stands in Gazebo |
| 2 | TF tree, joint state rate, foot position checked against the maths |
| 3 | 3D leg kinematics with hip abduction, forward and inverse |
| 4 | Body pose control: move the trunk with the feet planted |
| 5 | Foot trajectories: stance and swing, smooth at lift-off and touch-down |
| 6 | Crawl gait with body sway, support polygon and stability margin |
| 7 | Trot gait, diagonal pairs, tilt estimate, cycle-time sweep |
| 8 | /cmd_vel: velocity command to per-leg foot steps, including turning |
| 9 | IMU and leg odometry, /odom and the odom -> base_link transform |
| 10 | Simulation clock: every node on use_sim_time (found via an impossible measurement) |
| 11 | IMU attitude and heading feedback: the first closed loops |

## Phase A: locomotion solid - Days 12 to 14
- **12** Tune the balance gains against the simulator. Walking video. The Day 11 gains are guesses from a
  rough model, so this is what makes them trustworthy.
- **13** Evaluation harness. Scripted scenarios, automatic metric logging (distance, slip, tilt, heading
  error, cost of transport, joint effort), statistics over repeated runs. Built here, not at the end, so
  every later day reports numbers and the RL comparison has a baseline.
- **14** Terrain in the world: slopes and uneven ground. Measure where the current controller fails, which
  sets the targets for Phase B.

## Phase B: legs earn their keep - Days 15 to 19
- **15** Foot contact sensing and a stumble reflex: a foot that lands early or late adapts instead of
  kicking the body. **Decision point: does position control suffice, or is a move to effort/impedance
  interfaces needed?** That change touches the URDF, the controllers and every gait node.
- **16** Terrain-adaptive stance: body height and attitude over slopes, feet following the ground plane.
- **17** Kerb step up and down. The single most guide-dog-relevant leg skill.
- **18** Stair ascent.
- **19** Stair descent, and the Phase A metrics run over every terrain type.

## Phase C: sensing and mapping - Days 20 to 24
- **20** LiDAR.
- **21** Depth camera.
- **22** Building world, obstacle and drop-off detection.
- **23** Sensor TF tree and extrinsic checks.
- **24** SLAM: a map-referenced pose, which finally corrects the yaw drift of Day 9.

## Phase D: navigation - Days 25 to 27
- **25** Nav2 on a legged base: footprint, costmaps, velocity limits.
- **26** **Terrain-aware costmap layer**: stairs and kerbs as traversable-at-a-cost rather than obstacles,
  so the planner routes over what a wheeled robot must route around. The payoff for Phase B.
- **27** Route following.

## Phase E: guide dog proper - Days 28 to 33
- **28** Harness and handler model: a trailing person with real width, and tension on the handle.
- **29** Handler-aware clearance: plan for a 60 cm person a metre behind, not for the robot's own footprint.
- **30** Guiding behaviour: lead, pace-match, wait, resume.
- **31** **Intelligent disobedience**: refuse a command that would put the handler in danger, and
  communicate why. This is what a real guide dog is trained to do and what separates the project from an
  obstacle avoider.
- **32** Stop and alert; kerb and crossing protocol.
- **33** Safety state machine over all of it.

## Phase F: learned locomotion - Days 34 to 39
**Check first that the toolchain runs on this machine.** Isaac Lab or MuJoCo on WSL without a usable GPU may
be impractical. If so, drop this phase: it is the weakest value-per-day unless targeting locomotion research.
- **34** RL environment and reward design.
- **35** Training infrastructure and domain randomisation.
- **36-37** Train and iterate.
- **38** Deploy the policy behind the same /cmd_vel interface, so the whole stack above is unchanged.
- **39** Compare the policy against the hand-written trot on the Phase A metrics, and write up the result
  whichever way it goes.

## Phase G: finish - Days 40 to 43
- **40** Full experiment suite: repeatable scenarios, statistics, failure-mode analysis.
- **41** Tests, CI, documentation.
- **42** Demo video, README, LinkedIn post.
- **43** Interview preparation and resume.

---

## Stopping points
Each phase ends with something coherent to show:
- after A: a tuned, measured walking quadruped
- after B: one that crosses terrain a wheeled robot cannot
- after D: one that navigates, using that terrain skill
- after E: an actual guide dog
- after F: a comparison of hand-written and learned control
- after G: a documented, tested, presentable project

## Claims discipline
Claim only what has been built and measured. Through Day 11 that is: a quadruped that crawls and trots on
flat ground under velocity commands, with leg odometry and IMU attitude and heading feedback, about 10%
foot slip, in simulation, open loop apart from those two loops. Not walking on terrain, not guiding, not
autonomous.
