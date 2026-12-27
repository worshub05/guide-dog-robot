# robo_dog: a four-legged guide dog robot, built from scratch

**Author: Shubham Worlikar**  ·  A four-legged guide dog robot for a blind handler, in ROS 2 Jazzy and Gazebo Harmonic.  ·  [Roadmap](docs/roadmap.md)

A quadruped robot designed, modelled and controlled from scratch in ROS 2 Jazzy and Gazebo Harmonic:
our own 12-joint body, our own leg kinematics and (next) our own walking gait.
The goal is a guide dog for visually impaired people: it walks, sees low obstacles and drops,
and guides its user by a handle.

## Run it (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic)

## Robot
- 12 DOF: hip (sideways), thigh and calf (forward/back) on each leg
- Body 40 x 20 x 10 cm, legs 18 + 18 cm, 12.4 kg
- Position-controlled joints through ros2_control (gz_ros2_control)

## Progress
- Day 1: body model, own inverse kinematics, stands up from lying down ([notes](docs/day01_dog_model.md))
- Day 3: full 3D leg kinematics with the hip joint, adjustable stance width ([notes](docs/day03_leg_3d.md))
- Day 4: body pose control with feet planted: roll, pitch, yaw, height, shifts ([notes](docs/day04_body_pose.md))
- Day 5: foot trajectories, stance and swing with smooth lift-off and touch-down ([notes](docs/day05_foot_trajectories.md))
- Day 6: crawl gait with body sway and a stability margin check ([notes](docs/day06_crawl_gait.md))
- Day 7: trot gait with diagonal pairs and a tilt estimate ([notes](docs/day07_trot_gait.md))
- Day 8: /cmd_vel walking, velocity to foot steps with turning ([notes](docs/day08_cmd_vel_walking.md))
- Day 9: IMU and leg odometry, /odom and the odom -> base_link transform ([notes](docs/day09_imu_and_odometry.md))
- Day 10: simulation clock, every node on use_sim_time ([notes](docs/day10_simulation_clock.md))
- Day 11: IMU balance and heading feedback, the first closed loops ([notes](docs/day11_balance_feedback.md))
- Day 12: run metrics and a balance gain sweep ([notes](docs/day12_tuning.md))
- Day 13: a dog's body, and the centre-of-mass error it exposed ([notes](docs/day13_dog_body.md))
- Day 14: depth camera and LiDAR, and the blind zones they leave ([notes](docs/day14_sensors.md))
- Day 15: the house, generated from a tested floor plan ([notes](docs/day15_the_house.md))
- Day 16: the transform tree, checked against the live system, and RViz ([notes](docs/day16_frames_and_rviz.md))
- Day 17: SLAM — map predictions, config, and the debugging that took longer than the code ([notes](docs/day17_slam.md))
