# Tutorial Overview

The tutorial follows the order in which an autonomous vehicle is brought up: the
software first, then the car's sensors and actuators, then localization and planning on
a map of your own.

- **Part 1, the software, at a desk (1-7).** You drive an autonomous vehicle twice
  without owning one, take apart what you ran, and write a ROS 2 node of your own.
- **Part 2, the car (8-10).** You bring up the sensors, make the car drive and tune its
  speed controller, and calibrate the camera against the LiDAR.
- **Part 3, localization and planning (11-15).** You map a room, measure localization
  on the map, drive laps with Autoware's planner, stop for an obstacle, and test it all
  together on a four-stage course in the simulator.
- **Add-on feature (16).** ArUco markers with AutoSDV's own waypoint pursuit planner, in
  place of a LiDAR map and Autoware's planner.

Parts 2 and 3 are written so that any class, team or company with AutoSDV cars can run
them.

## Part 1: Software at a Desk

The two simulations teach different halves of the problem, and the order
matters: **first learn what the vehicle decides, with perception and
localization taken away; then put the real world back, and watch those two
become the hard part.**

### Planning vs Logging Simulation

| | Planning simulation | Logging simulation |
|---|---|---|
| **Teaches** | the planning component | what a real drive looks like |
| **Where the world comes from** | a kinematic model; you place the vehicle and the obstacles | recorded real sensor data from a real drive |
| **Pose** | *given.* You set it, and it is true by construction | **estimated** from LiDAR matched against the map |
| **Objects** | dummy cars you place by clicking | detected by perception, imperfectly |
| **What can go wrong** | routes, behaviors, trajectories | initialisation, scan matching, timing |
| **Needs** | the lanelet2 map only | the map, the point cloud map, a 2.8 GB rosbag |
| **GPU** | not needed | not needed if you pass two arguments |
| **Roughly** | a minute to start | a minute to start, then a 157 s replay |

The distinction that matters most is the **pose** row. In the planning
simulation the vehicle's position is something you assert; nothing can be wrong
with it. In the logging simulation the vehicle has to work out where it is from
LiDAR returns, and that estimate can be wrong, late, or lost, which is why the
second simulation feels like a real vehicle and the first does not.

### Pipeline Coverage

Against [the Autoware pipeline](../concepts/autoware-conventions.md):

![The Autoware pipeline in the two simulations: in the planning simulation sensing, localization and perception are replaced by the mouse and the vehicle by a kinematic model, while planning and control run for real; in the logging simulation everything runs for real except the vehicle interface, and sensing is fed from a recorded rosbag](../figures/diagrams/two-simulations.webp)

**Planning simulation**: sensing, localization and perception are replaced by
your mouse. Planning and control run for real.

**Logging simulation**: everything runs for real except the vehicle interface;
sensing is fed from a recording instead of from hardware.

Neither drives a physical vehicle. That is the whole point: every part of the
stack except the actuators can be exercised at a desk.

### Requirements

- A machine that completed [the installation](../getting-started/installation/overview.md)
  and [verification](../getting-started/installation/verify.md)
- A terminal with [the environment sourced](../concepts/environment.md): two
  lines, and everything on this page depends on them
- For the logging simulation, the COSS rosbag: `just coss download-rosbag`, about
  2.8 GB, fetched automatically by step 1

You do **not** need a vehicle, a LiDAR, a camera, or a GPU.

### COSS Park Map and Recording

Both simulations use the same site: **COSS Park**, in [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning).
Do not be misled by the directory's name: it holds the road network *and* the
point cloud map *and* an occupancy grid, and each simulation uses a different
one. [Step 5](./05-map-and-rosbag.md) opens it up.

The recording is 157 seconds from a real drive there. Worth knowing before you
watch it: **the vehicle is parked for the first 116 seconds**, then drives for
41 seconds at up to 1.58 m/s. Two minutes of a stationary vehicle is the correct
behaviour, not a broken replay.

### Chapter Order

1. **[First Run](./01-first-run.md)**: one command that does everything, so you
   see the finished thing working before you take it apart
2. **[Planning Simulation](./02-planning-simulation.md)**: the planning
   component, on its own
3. **[Logging Simulation](./03-logging-simulation.md)**: real sensor data, and
   localization that has to earn its answer
4. **[Launch Layers](./04-behind-the-recipe.md)**: what that first command
   actually ran, layer by layer
5. **[Map and Rosbag Data](./05-map-and-rosbag.md)**: what the data is
6. **[play_launch](./06-play-launch.md)**: the launcher this project uses, and
   when not to
7. **[ROS 2 Nodes, Topics and Launch](./07-ros2-instrumenting-a-drive.md)**: a
   package of your own with publishers, subscriptions, parameters, a service and a
   launch file, run against a recorded drive

Chapters 1-3 are the simulations proper. Chapters 4-6 explain what you have been doing,
and are what you will need when something eventually fails. Chapter 7 is the ROS 2 you
need for the rest of the tutorial.

## Parts 2 and 3: On the Car

| chapter | you build | on |
|---|---|---|
| **Part 2: the car** | | |
| **[8. Sensor Bring-up](08-bring-up-sensors.md)** | the car's sensors running, every topic, rate and frame checked, a first recording | the car, motor off |
| **[9. Vehicle Actuation and Speed Control](09-drive-the-vehicle.md)** | the ESC's PWM points measured, the car driven by hand, its built-in speed controller tuned | the car |
| **[10. LiDAR-Camera Calibration](10-lidar-camera-calibration.md)** | the camera's extrinsic pose from a board collection with LCTK, written into the car's sensor kit and verified in TF | the car (one recording), then a laptop |
| **Part 3: localization and planning** | | |
| **[11. Point-Cloud and Lanelet Maps](11-build-the-map.md)** | a point-cloud map with GLIM and a lanelet2 loop drawn in Vector Map Builder | the car (one drive), then any GPU machine |
| **[12. NDT Localization](12-localize-on-the-map.md)** | a localization report from the mapping drive replayed against the map | any GPU machine |
| **[13. Route Planning and Autonomous Driving](13-ndt-lap.md)** | a lap rehearsed in the RC simulator, then an autonomous lap: NDT localization, one goal, Auto; recorded and measured | the car |
| **[14. Obstacle Detection and Stopping](14-stop-for-an-obstacle.md)** | a box in the lane detected by LiDAR perception, and the car stopping before it | the car |
| **[15. Integration Test: The Full Course](15-integration-test.md)** | parking, U-turn, obstacle and speed stages driven in one engagement on a shipped course, then the real car's recording replayed | any machine |
| [Vector Map Builder Reference](vector-map-builder.md) | reference for chapter 11 | a browser |

## Add-on Feature

This chapter uses AutoSDV's own tools beside Autoware's built-in ones. Do it after
chapter 9.

| chapter | you build | on |
|---|---|---|
| **[16. ArUco Localization and Waypoint Pursuit](16-aruco-waypoint-pursuit.md)** | a surveyed map of printed ArUco boards and an autonomous U-turn on a taped route | the car |

**After the tutorial**, [Customizing AutoSDV](../guides/customizing/index.md) shows
where the levers are for a project of your own: how settings reach a node, debugging a
car that will not drive, plugging in perception and localization, and tested planning
recipes for 1 m lanes.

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
