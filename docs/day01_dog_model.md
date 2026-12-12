# Day 1: Building the dog's body and making it stand

## Goal
Build a four-legged robot from scratch (no one else's model), spawn it in Gazebo Harmonic,
and make it stand up from lying down using our own inverse kinematics.

## 1. The body plan: 12 joints
A dog leg here has 3 joints, so 4 legs give 12 degrees of freedom (DOF):

| Joint | Rotates about | What it does |
|-------|---------------|--------------|
| hip   | x (forward axis) | swings the leg out to the side (abduction) |
| thigh | y (sideways axis) | swings the leg forward and back |
| calf  | y | bends the knee |

Legs are named FL, FR, RL, RR (front/rear, left/right). Sizes: body 40 x 20 x 10 cm,
thigh 18 cm, calf 18 cm, total mass 12.4 kg.

Why three joints? The thigh and calf move the foot forward/back and up/down (walking).
The hip moves it sideways (balance, turning on the spot). Real dogs like Spot and Go2 use the same layout.

## 2. Frames and the zero pose
- x forward, y left, z up (ROS standard, REP 103).
- Zero angles = legs hang straight down.
- Knees bend **backward** (calf angle negative), like Go2 and Spot.

## 3. Inverse kinematics (IK): "where should the foot go?" -> joint angles
In the side view a leg is a 2-link arm (thigh L1, calf L2).

Forward kinematics (angles -> foot):

    x = -L1 sin(q1) - L2 sin(q1 + q2)
    z = -L1 cos(q1) - L2 cos(q1 + q2)

Inverse kinematics (foot -> angles):
1. Distance hip to foot: d = sqrt(x^2 + z^2). If d > L1 + L2, the foot is out of reach.
2. Knee angle from the law of cosines: cos(q2) = (d^2 - L1^2 - L2^2) / (2 L1 L2), and we take q2 negative for a backward knee.
3. Thigh angle = direction to the foot minus the offset the bent knee creates:
   q1 = atan2(-x, -z) - atan2(L2 sin q2, L1 + L2 cos q2).

Example: standing at 0.26 m gives thigh 0.764 rad and calf -1.528 rad.
The unit test checks IK then FK returns the same foot position (`test/test_kinematics.py`).

Why IK matters: walking is planned in **foot positions** (lift the foot, swing it forward, put it down).
IK turns those foot positions into joint angles. That is the core of our own gait next.

## 4. ros2_control: how commands reach the joints

    stand node --(/leg_controller/commands, 12 numbers)--> leg_controller
      --> controller_manager --> gz_ros2_control hardware --> Gazebo joints
    Gazebo joints --> joint_state_broadcaster --> /joint_states

- **Hardware interface** (`gz_ros2_control/GazeboSimSystem`): the "driver". In simulation it talks to Gazebo; on a real robot you swap only this for the motor driver.
- **Command interface**: what we send (here: position).
- **State interface**: what we read (position, velocity).
- **Controllers**: `joint_state_broadcaster` publishes joint states; `leg_controller` (JointGroupPositionController) takes 12 target angles.
- The 12 numbers follow the order in `config/controllers.yaml`.

## 5. Problem designed out: limp legs at spawn
Before the controllers load, nothing holds the joints, so the robot would collapse.
Fix: each joint's `initial_value` starts the dog crouched (feet 0.16 m below the hips),
and the hardware holds that pose until our node takes over. The crouch angles are
computed in xacro with the same IK formula, so the URDF and the Python code agree.

## 6. Inertia
Every moving link needs mass and inertia, or physics breaks (links fly off or jitter).
We use the box formula, for example Ixx = m (y^2 + z^2) / 12.
`base_link` has no mass (the KDL library behind robot_state_publisher dislikes a root with inertia),
so the body mass sits in `trunk`, joined by a fixed joint.

## Interview questions
1. Why does each leg need 3 joints? What does each do?
2. Derive the inverse kinematics of a 2-link leg. Why are there two solutions, and which did you pick?
3. What happens if the target foot position is out of reach? How do you handle it?
4. Explain ros2_control: hardware interface, command interface, state interface, controller manager.
5. Why do the controllers start only after the robot is spawned?
6. Why does a root link with inertia cause a warning, and how did you avoid it?
7. Why is position control a reasonable start, and why do real quadrupeds often use torque control instead?
8. What would change to move this from Gazebo to a real robot?
