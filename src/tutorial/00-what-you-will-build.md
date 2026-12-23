# Tutorial Overview

The tutorial follows the order in which an autonomous vehicle is brought up: the
software, then the car's sensors and actuators, then localization and planning on a
map of your own. Any class, team or company with AutoSDV cars can run Parts 2 and 3.

- **Part 1, the software, at a desk (1-7).** You drive an autonomous vehicle twice
  without owning one, take apart what you ran, and write a ROS 2 node of your own.
- **Part 2, the car (8-10).** You bring up the sensors, make the car drive and tune its
  speed controller, and calibrate the camera against the LiDAR.
- **Part 3, localization and planning (11-15).** You map a room, measure localization
  on the map, drive laps with Autoware's planner, stop for an obstacle, and test it all
  together on a four-stage course in the simulator.
- **Add-on feature (16).** ArUco markers with AutoSDV's own waypoint pursuit planner, in
  place of a LiDAR map and Autoware's planner.

## Part 1: Software at a Desk

The order matters: **first learn what the vehicle decides, with perception and
localization taken away; then put the real world back, and watch those two become
the hard part.**

### Planning vs Logging Simulation

| | Planning simulation | Logging simulation |
|---|---|---|
| **Teaches** | the planning component | what a real drive looks like |
| **World** | a kinematic model; you place the vehicle and obstacles | sensor data recorded on a real drive |
| **Pose** | *given*: you set it, so it is true | **estimated** from LiDAR matched against the map |
| **Objects** | dummy cars you place by clicking | detected by perception, imperfectly |
| **What can go wrong** | routes, behaviors, trajectories | initialisation, scan matching, timing |
| **Needs** | the lanelet2 map | the map, the point cloud map, a 2.8 GB rosbag |
| **GPU** | not needed | not needed if you pass two arguments |
| **Time** | a minute to start | a minute to start, then a 157 s replay |

The **pose** row matters most: a pose you assert cannot be wrong, while a pose
estimated from LiDAR can be wrong, late or lost. That is why the second simulation
feels like a real vehicle.

### Pipeline Coverage

Against [the Autoware pipeline](../concepts/autoware-conventions.md):

![The Autoware pipeline in the two simulations: in the planning simulation sensing, localization and perception are replaced by the mouse and the vehicle by a kinematic model, while planning and control run for real; in the logging simulation everything runs for real except the vehicle interface, and sensing is fed from a recorded rosbag](../figures/diagrams/two-simulations.webp)

- **Planning simulation**: your mouse replaces sensing, localization and perception;
  planning and control run for real.
- **Logging simulation**: everything runs for real except the vehicle interface;
  sensing is fed from a recording.

Neither drives a physical vehicle, so every part of the stack except the actuators
can be exercised at a desk.

### Requirements

- A machine that completed [the installation](../getting-started/installation/overview.md)
  and [verification](../getting-started/installation/verify.md)
- A terminal with [the environment sourced](../concepts/environment.md) (two lines)
- For the logging simulation, the COSS rosbag: `just coss download-rosbag`, about
  2.8 GB, fetched automatically by step 1

You do **not** need a vehicle, a LiDAR, a camera, or a GPU.

### COSS Park Map and Recording

Both simulations use **COSS Park**, in [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning).
Despite the name, the directory holds the road network, the point cloud map and an
occupancy grid; [chapter 5](./05-map-and-rosbag.md) opens it up.

The recording is 157 seconds of a real drive there. **The vehicle is parked for the
first 116 seconds**, then drives for 41 seconds at up to 1.58 m/s; the long stationary
start is not a broken replay.

### Chapter Order

1. **[First Run](./01-first-run.md)**: one command that does everything, so you see
   the finished thing before you take it apart
2. **[Planning Simulation](./02-planning-simulation.md)**: the planning component alone
3. **[Logging Simulation](./03-logging-simulation.md)**: real sensor data, and
   localization that has to earn its answer
4. **[Launch Layers](./04-behind-the-recipe.md)**: what the first command ran, layer by layer
5. **[Map and Rosbag Data](./05-map-and-rosbag.md)**: what the data is
6. **[play_launch](./06-play-launch.md)**: the launcher this project uses
7. **[ROS 2 Nodes, Topics and Launch](./07-ros2-instrumenting-a-drive.md)**: a package
   of your own, run against a recorded drive

Chapters 4-6 explain what you have been doing, and are what you need when something
fails.

## Parts 2 and 3: On the Car

| chapter | you build | on |
|---|---|---|
| **Part 2: the car** | | |
| **[8. Sensor Bring-up](08-bring-up-sensors.md)** | the sensors running, topics, rates and frames checked, a first recording | the car, motor off |
| **[9. Vehicle Actuation and Speed Control](09-drive-the-vehicle.md)** | the ESC's PWM points measured, the car driven by hand, its speed controller tuned | the car |
| **[10. LiDAR-Camera Calibration](10-lidar-camera-calibration.md)** | the camera's extrinsic pose from LCTK, written into the sensor kit and checked in TF | the car (one recording), then a laptop |
| **Part 3: localization and planning** | | |
| **[11. Point-Cloud and Lanelet Maps](11-build-the-map.md)** | a point-cloud map with GLIM and a lanelet2 loop in Vector Map Builder | the car (one drive), then a GPU machine |
| **[12. NDT Localization](12-localize-on-the-map.md)** | a localization report from the mapping drive replayed against the map | a GPU machine |
| **[13. Route Planning and Autonomous Driving](13-ndt-lap.md)** | a lap rehearsed in the RC simulator, then an autonomous lap, recorded and measured | the car |
| **[14. Obstacle Detection and Stopping](14-stop-for-an-obstacle.md)** | a box in the lane detected by LiDAR, and the car stopping before it | the car |
| **[15. Integration Test: The Full Course](15-integration-test.md)** | parking, U-turn, obstacle and speed stages in one engagement, then the real car's recording replayed | any machine |
| [Vector Map Builder Reference](vector-map-builder.md) | reference for chapter 11 | a browser |

## Add-on Feature

This chapter uses AutoSDV's own tools in place of Autoware's. Do it after chapter 9.

| chapter | you build | on |
|---|---|---|
| **[16. ArUco Localization and Waypoint Pursuit](16-aruco-waypoint-pursuit.md)** | a surveyed map of printed ArUco boards and an autonomous U-turn on a taped route | the car |

**After the tutorial**, [Customizing AutoSDV](../guides/customizing/index.md) shows
how settings reach a node, how to debug a car that will not drive, how to plug in
perception and localization, and tested planning recipes for 1 m lanes.

### Safety and Preparation on the Car

- **The software.** An AutoSDV clone built on the car, and on your own machine if you
  work off the car: [Recommended Installation](../getting-started/installation/recommended.md).
  Each car is selected by `vehicle_id:=<instance>`; see
  [On the Vehicle](../running/on-the-vehicle.md).
- **The simulation first.** Where a chapter has a simulated or replayed half, do it
  before the car moves. Most failures show up there at no cost.
- **A person on the transmitter.** Whenever the car may move under software control,
  someone holds the transmitter and switches to manual at the first doubt.
- **Batteries.** Check both, the drive battery and the computer's, before every run.
- **Keep every bag.** A recording replays at your desk; a run that was not recorded
  cannot be studied.
