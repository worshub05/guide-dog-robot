# Day 3: The full 3D leg (adding the hip)

## Why Day 1's maths was not enough
Day 1 solved a leg in its own side view (x-z plane): two joints, thigh and calf.
A real leg also has a hip joint that swings the whole leg sideways about the x axis.
Without it the dog can only move its feet forward, back, up and down, never sideways,
so it could not balance, turn on the spot or place its feet wider.

## Geometry
In the hip frame (origin on the hip axis, x forward, y left, z up):
- The thigh joint sits d = side * 0.06 m to the side of the hip axis (side = +1 left, -1 right).
- The planar leg gives a foot position (x_l, z_l) in its own plane.
- The hip angle q0 rotates that plane about the x axis.

Forward kinematics:

    x = x_l
    y = cos(q0) * d - sin(q0) * z_l
    z = sin(q0) * d + cos(q0) * z_l

## Inverse kinematics in three steps
1. Rotation keeps lengths: y^2 + z^2 = d^2 + z_l^2, so the planar depth is
   z_l = -sqrt(y^2 + z^2 - d^2). If that is not positive, the foot is too close to the hip axis.
2. The foot's angle in the y-z plane is q0 plus the planar leg's own angle, so
   q0 = atan2(z, y) - atan2(z_l, d).
3. The planar leg (x, z_l) is the 2-link problem from Day 1: (q1, q2) = leg_ik(x, z_l).

Left and right legs use the same formulas; only the sign of d changes.
The hip axis is +x for all four hips in the URDF, so a wider stance gives a positive q0 on the
left legs and a negative q0 on the right legs.

## What we checked
- 23 unit tests: IK then FK returns the same foot for both sides and many positions.
- Straight-down feet give q0 = 0, and width 0 reproduces the Day 1 stand exactly.
- A 4 cm wider stance gives hips of +0.162 rad (left) and -0.162 rad (right).

## Try it
    ros2 run robo_dog stand
    ros2 run robo_dog stand --ros-args -p height:=0.24 -p width:=0.04
Check the foot with
    ros2 run tf2_ros tf2_echo base_link FL_foot
(expected y = 0.16 with width 0.04, z = -0.24).

## Interview questions
1. Why does a quadruped leg need a hip (abduction) joint? What can't it do without it?
2. Derive the 3D IK for a 3-joint leg. Where does the square root come from?
3. How do left and right legs differ in the maths, and why is only the sign of d different?
4. Which foot positions are unreachable, and how does the code report them?
5. How would you test IK without a simulator?
6. There can be more than one IK solution (elbow up or down). How did we pick one?
