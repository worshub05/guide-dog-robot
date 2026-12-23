# robo_dog roadmap

**Author: Shubham Worlikar.** A four-legged guide dog robot for a blind handler, built from scratch in
ROS 2 Jazzy and Gazebo Harmonic. The dog lives in a simulated home, carries the sensors a guide dog would
need, listens to spoken commands from its master, and leads that master safely around the house.

Every day: understand the concept, write the code, run it in the simulator, measure it, write the note with
interview questions, push.

## The idea
A blind person speaks to their guide dog: "forward", "left", "find the door", "halt". The dog obeys, but it
also refuses when obeying would be dangerous, and it leads rather than follows. This project builds that
loop end to end in simulation: a dog-shaped quadruped with depth vision and LiDAR, a mapped home, a master
who walks behind on a harness, a spoken command interface, and the safety behaviour that makes the whole
thing a guide dog rather than a robot that happens to avoid walls.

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

Measured so far: about 10% foot slip, real-time factor 0.83, odometry recovers 0.079 m/s against a
commanded 0.080, body-height estimate matches ground truth. 120 tests passing.

## Phase A: make it a dog - Days 12 to 14
- **12** Tune the balance gains against the simulator. The Day 11 gains are guesses from a rough model, so
  this is what makes them trustworthy. Walking video.
- **13** Give it a dog's body: tapered trunk, neck, head, muzzle, ears, tail, all from primitives so the
  geometry is original and the licensing clean. A pan-and-tilt neck joint so it can look around. Mass and
  inertia kept consistent, and the Day 12 gait metrics re-run to prove the gaits still work.
- **14** Sensors on the head: an RGB-D camera as the eyes, a LiDAR for mapping. Bridged into ROS and
  checked in RViz. A depth camera, not a plain one, because a guide dog must see shape at distance and must
  see a DROP, which a 2D LiDAR cannot detect at all.

## Phase B: the home - Days 15 to 17
- **15** Build the house: rooms to human scale, walls, doorways with thresholds, furniture (table, chairs,
  sofa, bed, kitchen counter). Scale matters: a 0.80 m doorway is the real constraint on a dog leading a
  person through it.
- **16** Sensor TF tree and extrinsic checks, plus an RViz configuration that shows the dog, its frames and
  both sensors at once.
- **17** SLAM: map the house. This also gives a map-referenced pose, which finally corrects the yaw drift
  left over from Day 9.

## Phase C: navigation indoors - Days 18 to 20
- **18** Nav2 on the dog: footprint, costmaps, velocity limits, recovery behaviours.
- **19** Named places: "door", "kitchen", "sofa", "bed", "bathroom" stored against map coordinates. This is
  the piece that makes "find the door" mean something, and it is a small file plus a lookup, not magic.
- **20** Go-to-place: send a place name and the dog navigates there and reports arrival.

## Phase D: the master - Days 21 to 24
- **21** Add the master to the simulation: a person-sized model with real width, positioned behind the dog.
- **22** The harness: a modelled link holding the master at a fixed distance and bearing, so the dog's
  motion actually drags the person along.
- **23** Handler-aware clearance. The central guide-dog idea: plan for a body about 60 cm wide walking a
  metre behind, not for the dog's own footprint. A gap the dog fits through is not necessarily a gap the
  pair fits through.
- **24** Pace matching: lead, notice the master lagging, wait, resume. A guide dog leads; it does not race
  ahead or trail behind.

## Phase E: listening - Days 25 to 28
- **25** Command interface: a `/voice_command` topic, a defined vocabulary and grammar, and a typed-command
  publisher. Typed first because it is certain to work and it separates the language problem from the
  behaviour problem.
- **26** Command execution: each command mapped to behaviour. Movement (forward, back, left, right, halt,
  slow), destinations (find the door, find the kitchen), posture (sit, stand, wait, come). Every command
  goes through the safety layer rather than straight to the legs.
- **27** Real speech recognition: Vosk offline, about 40 MB, CPU only. **Risk: WSL2 has no audio device by
  default, so a live microphone may not work.** Fallback, which still demonstrates genuine recognition, is
  feeding recorded audio files through the recogniser. A live mic only if WSL audio cooperates.
- **28** Spoken replies: the dog answers so a blind master knows what it is doing. "Going to the door."
  "Blocked, waiting." "No, there is a step." Text to speech, offline.

## Phase F: safety and guiding - Days 29 to 32
- **29** Obstacle and drop detection from the depth camera. Drops matter most: a step down or an open
  stairwell is what injures a blind handler.
- **30** Stop and alert: the dog stops, holds position and signals when the way ahead is unsafe.
- **31** **Intelligent disobedience**: refuse a command that would put the master in danger, and say why.
  A real guide dog is trained to disobey "forward" at a kerb with a car coming. This is the behaviour that
  separates this project from an obstacle avoider, and it is cheap to build once Phases D and F exist.
- **32** Safety state machine over all of it, with the priority order written down: handler safety first,
  then the command, then efficiency.

## Phase G: finish - Days 33 to 36
- **33** Full scenario runs with metrics: command success rate, time to destination, clearance margins kept
  for the master, false and missed hazard detections.
- **34** Tests, CI, documentation.
- **35** Demo video, README, LinkedIn post.
- **36** Interview preparation and resume.

## Optional, later
- **Thresholds and a single step between rooms.** Cheap, and it is the honest answer to "why legs instead
  of wheels?" A wheeled base cannot cross a 4 cm threshold; a dog steps over it.
- **Learned locomotion (RL).** Train a gait policy and compare it against the hand-written trot. Parked:
  it needs a GPU and a different toolchain, and it is a separate project rather than part of this one.

---

## Stopping points
Each phase ends with something coherent to show:
- after A: a dog-shaped quadruped that walks and sees
- after B: one that has mapped a house
- after C: one that navigates to a named room
- after D: one that leads a person safely through doorways
- after E: one that takes spoken orders and answers
- after F: an actual guide dog, including when it says no
- after G: a documented, tested, presentable project

## Claims discipline
Claim only what is built and measured. Through Day 11 that is: a quadruped that crawls and trots on flat
ground under velocity commands, with leg odometry and IMU attitude and heading feedback, about 10% foot
slip, in simulation. Not vision, not navigation, not guiding, not voice.
