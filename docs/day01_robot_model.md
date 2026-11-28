# Day 1: the robot model, the world and the sensors

## What we built
- `urdf/guide_dog.urdf`: the robot. A 40 × 30 cm base on two driven wheels and two casters, a 360°
  LiDAR on a short mast, a depth camera at the front tilted 30° down, and a rigid handle at the back
  with the grip 0.85 m above the floor.
- `worlds/building.sdf`: a 12 × 7 m building: a corridor, two rooms with 0.8 m doorways, furniture,
  a pillar in the corridor and a 12 cm red box that is lower than the LiDAR.
- `launch/sim.launch.py`: starts Gazebo, publishes the robot's frames, puts the robot in the world and
  starts the ROS <-> Gazebo bridge.
- `config/bridge.yaml`: which topics cross between Gazebo and ROS 2.
- `guide_dog_robot/sensor_check.py`: checks every sensor is alive and sensible.

## Concepts

**URDF (Unified Robot Description Format).** An XML file describing the robot as *links* (rigid
parts: shape for drawing, shape for collisions, mass and inertia) connected by *joints* (fixed,
continuous for wheels, revolute for arms). ROS tools and Gazebo both read it.

**Inertia.** How hard a part is to rotate. For a solid box of mass m and sides a, b, c:
Ixx = m(b² + c²)/12 and so on. Wrong inertias make a simulated robot wobble, tip or slide.

**TF (transforms).** Every part has its own coordinate frame. `robot_state_publisher` reads the URDF
and publishes where each frame is relative to its parent, so any node can ask "where is the LiDAR
point in the robot's base frame?". The chain is `odom → base_footprint → base_link → lidar_link`.

**Differential drive.** Two wheels driven separately. Forward speed v and turn rate ω give wheel speeds
v_left = v − ω·b/2 and v_right = v + ω·b/2 (b = wheel separation, 0.34 m here). The Gazebo DiffDrive
system turns `/cmd_vel` (v, ω) into wheel speeds and integrates them into `/odom` (wheel odometry) and
the `odom → base_footprint` transform.

**Gazebo Harmonic and the bridge.** The new Gazebo (gz sim) is a separate program with its own message
system (gz transport), not a ROS node. `ros_gz_bridge` translates chosen topics in each direction:
`/cmd_vel` into Gazebo, `/scan`, `/odom`, `/tf`, camera images and `/clock` out to ROS. If a topic is
missing from `config/bridge.yaml`, ROS simply never sees it. A world file must also list the Gazebo
systems it needs (physics, sensors, scene broadcaster, user commands).

**Simulated time.** Gazebo may run slower or faster than real time. It publishes its own clock on
`/clock`, and nodes started with `use_sim_time:=true` use that clock, so timestamps and timers match the
simulation.

**Why two sensors.** The LiDAR sees a flat slice 19 cm above the floor all round the robot: walls,
people, furniture legs. Anything lower (a step down, a kerb, a low box) is invisible to it. The depth
camera looks down at the floor ahead and sees drops and low obstacles, which matter most for a
blind person walking behind.

**Optical frame.** Cameras use a different axis convention (z forward, x right, y down) from robot
bodies (x forward, y left, z up). That is why the camera has an extra `camera_optical_frame` rotated
by (−90°, 0, −90°).

**QoS (quality of service).** Sensor data is usually sent "best effort" (a lost scan is replaced by the
next one). A best-effort subscriber can receive from a reliable publisher, but a reliable subscriber
receives nothing from a best-effort publisher, so sensor subscribers use the sensor-data QoS profile.

## Interview questions you should now be able to answer
1. What is the difference between a link's visual and collision geometry, and why keep them separate?
2. What does `robot_state_publisher` do, and what happens if it is not running?
3. Derive the wheel speeds of a differential-drive robot from v and ω.
4. Why does wheel odometry drift, and what can correct it?
5. What can a 2D LiDAR not see? Which sensor covers it?
6. What is a camera optical frame, and why is it rotated relative to the camera body frame?
7. Why might a subscriber get no messages from a Gazebo sensor topic? (topic not bridged, QoS mismatch)
8. What does ros_gz_bridge do, and why is it needed with Gazebo Harmonic?
9. What is `use_sim_time`, and what goes wrong if one node uses it and another does not?

## What we saw on the first run
- All sensors alive: LiDAR 8–9 Hz, odometry 43–44 Hz, depth camera 13–14 Hz (about 10 % below the
  set rates because Gazebo ran slightly slower than real time).
- **Wheel slip.** The robot drove into the pillar and stopped, but its wheels kept turning: odometry
  kept counting and ended about 3.6 m wrong, while the LiDAR distance to the pillar showed where the
  robot really was. Wheel odometry measures wheel rotation, not motion; SLAM and localisation (Days 3–4)
  correct it by matching the LiDAR against a map.
- **A useless first depth check.** "Closest point on the centre line" was always the floor just in front
  (0.14 m), so it could never show an obstacle. The fix: turn each depth pixel into a 3D point in the
  robot frame and classify it by its height above the floor (obstacle above +3 cm, drop below −3 cm).
  A step down is reported where the floor ends, because the edge hides the lower floor just behind it.
- Interview takeaway: always ask what a number can and cannot tell you before trusting it.
