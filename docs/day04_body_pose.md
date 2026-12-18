# Day 4: Body pose control (feet planted, body moves)

## Why this matters
A walking dog never moves a foot that is on the ground: it moves the body over it.
Balance, turning and walking all rest on one operation: "keep these four feet where they are
while the trunk moves and rotates". Today we build it.

## Idea
Let the world frame be the trunk frame when the dog stands at its nominal pose. The four planted
feet are then fixed points P_nominal. Now move the trunk to position t and orientation R:

    p_body = R^T (P_nominal - t)        # the foot as the trunk sees it
    p_hip  = p_body - hip_position      # the foot as the hip sees it
    (q0, q1, q2) = leg_ik_3d(p_hip)     # joint angles from Day 3

R = Rz(yaw) * Ry(pitch) * Rx(roll). The trunk moves, the feet do not.
Raising the body by dz means the feet are dz further below the trunk, so legs extend.

## What to look for when you run it
- roll: left legs extend while right legs bend (and the reverse); hips open the same way.
- pitch: front legs extend while rear legs bend.
- yaw: the four hip angles differ because the feet are rotated around the trunk.
- height: all four legs extend or bend together.
- forward-back and side-to-side: the dog shifts its weight; the centre of mass moves over the feet.

## What we checked (36 unit tests in total)
- Neutral pose equals the Day 3 stand exactly.
- Feet stay planted: joint angles -> forward kinematics -> back to world gives the original foot
  points, for roll, pitch, yaw, shifts and a mix of all of them.
- Pitch changes front and rear legs by the exact amount the geometry predicts.
- 2166 sampled poses across the demo motions stay inside the URDF joint limits.
- An unreachable pose raises an error that names the leg.

## Run it
    ros2 launch robo_dog sim.launch.py       # terminal 1
    ros2 run robo_dog body_demo              # terminal 2 (do not also run `stand`)
    ros2 run robo_dog body_demo --ros-args -p amp:=0.5   # half-size moves

## Interview questions
1. Why is "feet planted, body moves" the core operation of legged locomotion?
2. Derive the foot position in the hip frame from a trunk pose. Why the transpose of R?
3. Which rotation order does R use, and why does the order matter?
4. Why must the body's centre of mass stay over the support polygon, and what is that polygon here?
5. How would you detect that a requested body pose is unreachable before sending it?
6. Why do roll and pitch change the leg lengths in opposite directions on opposite sides?
