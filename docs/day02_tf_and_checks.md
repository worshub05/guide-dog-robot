# Day 2: TF tree, RViz, and checking the kinematics in simulation

## The TF tree
base_link -> trunk -> {FL,FR,RL,RR}_hip -> _thigh -> _calf -> _foot
- Fixed joints (base_link->trunk, calf->foot) are static transforms (tf2 shows rate 10000).
- Revolute joints are published by robot_state_publisher from /joint_states.
- TF is a tree: every frame has exactly one parent, so any frame can be expressed in any other.

## Checking the maths against the simulator
tf2_echo base_link FL_foot gave (0.170, 0.120, -0.260), exactly what kinematics.py predicts:
hip x 0.17, hip y 0.06 + 0.06 sideways offset, standing height 0.26.
The foot frame is tilted by -0.764 rad = thigh + calf angle (0.764 - 1.528); the foot position is still right.
TF is computed from joint angles, so this proves the model matches the maths, not that the body is balanced.

## Measurements
- /joint_states rate: about 170 Hz average (target 200 Hz), jitter a few milliseconds. Fast enough for a gait loop.

## Things we saw
- /joint_states lists joints in a different order from our command order, so code must map by name.
- gz_ros2_control warned that the controller period (5 ms) is longer than the physics step (1 ms). Harmless.
- A stale workspace link (go2_ws) in install/setup.bash was fixed by rebuilding from a clean shell.

## Interview questions
1. What is a TF tree and why must it be a tree?
2. Static vs dynamic transforms: how does tf2 treat each, and what publishes them?
3. How would you verify a robot model matches your kinematics?
4. Why map joints by name instead of by index?
5. Why does the joint-state rate matter for a legged robot's control loop?
