# Guide Dog Robot

A wheeled robot that leads a blind or partially sighted person through a building on a rigid handle,
like a guide dog's harness. It plans a safe route, walks at the person's pace, stops at drops and
obstacles, and tells the person what is around through vibrations in the handle and short voice messages.

ROS 2 Jazzy · Gazebo Harmonic · Ubuntu 24.04 · Python · Nav2 · slam_toolbox

## Roadmap

| Stage | Days | What gets built |
|---|---|---|
| 1. Robot and world | 1–2 | Robot model (URDF), indoor building, sensors, driving by keyboard |
| 2. Map and navigate | 3–5 | SLAM map of the building, localisation, Nav2 route to a named room |
| 3. Walking together | 6–8 | Simulated person on the handle, speed from the handle force, stop when the person stops |
| 4. Safety | 9–12 | Drops and low obstacles from the depth camera, path wide enough for robot + person, safety monitor |
| 5. Feedback | 13–14 | Vibration patterns and spoken messages |
| 6. Testing | 15–17 | Scenario suite, falsification, CI |
| 7. Real robot | 18–24 | Hardware build, drivers, sim-to-real |
| 8. Evaluation | 25–27 | User study, video, write-up |

## Build

    mkdir -p ~/robodog_ws/src && cd ~/robodog_ws/src
    git clone https://github.com/worshub05/guide-dog-robot.git guide_dog_robot
    cd ~/robodog_ws && colcon build --symlink-install && source install/setup.bash

## Run (Day 1)

    ros2 launch guide_dog_robot sim.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ros2 run guide_dog_robot sensor_check.py

Learning notes for every day are in [docs/](docs/).
# guide-dog-robot
