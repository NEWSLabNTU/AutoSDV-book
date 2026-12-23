# 15. Integration Test: The Full Course

Drive a four-stage course end to end with no car: a parking stop, a U-turn, an obstacle
and a speed section, all in one engagement in the
[RC simulator](../guides/rc-simulator.md), on a real course's maps. Then replay the
real car's recording of the same course. Every chapter before this one tested one
part; this one tests them together, and each stage has the setting that makes it pass.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video controls muted playsinline preload="metadata"
         poster="../../figures/course-run/indoor-course-run.jpg"
         style="width: 100%; border-radius: 8px;">
    <source src="../../figures/course-run/indoor-course-run.webm" type="video/webm">
  </video>
  <figcaption>The goal: car B on the course, all four stages in one autonomous pass of
  118 s, 3.66 m/s peak. Recorded by Team 3 of the 2026 NTU Software-Defined Vehicles
  course and published with their permission.</figcaption>
</figure>

## What You Need

An AutoSDV build (chapter 1), and the course: the maps and a recording of one real lap
by Team 1 of the same class, also published with their permission.
[`indoor-course-run.tar.zst`](https://newslabn.csie.ntu.edu.tw/drive/d/s/1BDtpPxXF1ip7p5nZlx6GtjzycYBrDFW/_-fuQFgrZUE1Leodd-a6N5X6SWo-X0eA-jbFAIkSawQ0),
2.2 GB:

```bash
cd ~/AutoSDV/data
# after downloading indoor-course-run.tar.zst here:
echo "aa253d769a7fa19cba769a469e48f7c9928ca34aa88e131e618a7c7e1596fdd5  indoor-course-run.tar.zst" | sha256sum -c
tar -I zstd -xf indoor-course-run.tar.zst      # data/indoor-course-run/{map,bag}
```

## The Course

The point cloud is the survey (chapter 11); the lanelet2 map drawn over it is the
course. It is one open route of 14 lanelets, about 100 m, not a loop:

![The course's lanelet2 map over its point cloud: lanelets coloured by speed limit (2, 3, 3.6 and 10.8 km/h), the parking bay with its stop line, a second stop line, the U-turn bulb, the box on the straight, the bump and fast lanelets of the speed section, start and goal](../figures/course-run/course-lanelet2.webp)

![The real lap over the point cloud map, coloured by speed: start, parking stop, U-turn, obstacle stop and the speed section at 2.7 m/s](../figures/course-run/course-pointcloud-lap.webp)

| | Stage | Drawn as | Passes when |
|---|---|---|---|
| 1 | Parking | the lane runs through a bay (lanelet 677); a stop line at its exit | the car slows, stops in the bay 0.4 m or more right of the lane, waits 2 s or more, drives on |
| 2 | U-turn | a bulb (729), 0.5 m wide, at 2 km/h | the car turns round inside a 4 × 4 m area |
| 3 | Obstacle | nothing: you place a box on lanelet 773 | the car stops before it, or passes it, without contact |
| 4 | Speed | a slow bump (339, 3.6 km/h), then a fast straight (380) | 1 m/s or more on average, up to 3 m/s at the top, then a controlled stop |

## Step 1: Baseline Run

Start the simulator with object recognition on, so a placed box reaches planning:

```bash
just sim rc map:=$PWD/data/indoor-course-run/map enable_object_recognition:=true
```

In a second terminal, once the web UI reads *Startup complete*, place the car on the start
(the simulator spawns it facing +x; the course starts west), set the one goal at the end
of the fast straight, place the box, and engage:

```bash
ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization \
  "{pose: [{header: {frame_id: map}, pose: {pose: {position: {x: 0.55, y: 0.16, z: 0.0}, orientation: {z: 0.9997, w: 0.0262}}}}]}"
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute "{}"
ros2 service call /api/routing/set_route_points autoware_adapi_v1_msgs/srv/SetRoutePoints \
  "{header: {frame_id: map}, option: {allow_goal_modification: false},
    goal: {position: {x: 6.38, y: 24.87, z: 0.0}, orientation: {z: -0.0872, w: 0.9962}}, waypoints: []}"
ros2 topic pub --once -w 0 /simulation/dummy_perception_publisher/object_info tier4_simulation_msgs/msg/DummyObject \
  "{header: {frame_id: map}, id: {uuid: [1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]},
    initial_state: {pose_covariance: {pose: {position: {x: -20.84, y: 14.07, z: 0.15}, orientation: {z: 0.682, w: 0.7314}}}},
    classification: {label: 0, probability: 1.0}, shape: {type: 0, dimensions: {x: 0.3, y: 0.3, z: 0.3}},
    max_velocity: 0.0, min_velocity: 0.0, action: 0}"
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"
```

When the car has stopped before the box, about 90 s in, take the box away and the car
drives on by itself:

```bash
ros2 topic pub --once -w 0 /simulation/dummy_perception_publisher/object_info tier4_simulation_msgs/msg/DummyObject \
  "{header: {frame_id: map}, id: {uuid: [1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]}, action: 2}"
```

The same in RViz: **2D Pose Estimate** at the start dragged west, **2D Goal Pose** at the
end of the straight, a dummy object from the tool bar on lanelet 773 (a dummy car or
pedestrian is held to its class's margins, not a box's).

With the shipped settings the car drives every stage in one go, in a little over two
minutes, and falls short in two places: it waits only 1 s at the parking line, and the
speed section peaks at 2.91 m/s, short of 3 m/s. The next step goes through the stages
in turn. Parameter files are read at start-up: edit, then restart `just sim rc`.

## Step 2: Per-Stage Settings

### Parking: Wait at the Stop Line

The bay is part of the lane, so the route drives through it; the stop line makes
Autoware's `stop_line` module stop the car with its **front on the line**, hold, and drive
on along the same route. No second goal, so the engagement is never interrupted. Raise
the hold in
[`src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/stop_line.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/stop_line.param.yaml):

| Key | Shipped | Course |
|---|---|---|
| `stop_line.stop_duration_sec` | 1.0 | 3.0 |

Measured: the car stops 1.0–1.1 m right of the lane, waits 3.0 s, braking at about
1.1 m/s². Tips:

- Draw the stop line where the car's **front** should be: `base_link` stops about 0.6 m
  before it.
- The second stop line (lanelet 709) costs a second 3 s stop; delete its regulatory
  element if you do not want it.
- A stop line is more repeatable than a goal in the bay, and a second goal would end the
  engagement between the two legs.

### U-turn: Resample the Center Line

The car turns no tighter than 0.88 m (wheelbase 0.319 m over the tangent of its 20°
steering limit); the bulb is about 0.77 m at its tightest. The map loader resamples each
lanelet's center line every `center_line_resolution` metres, and at the shipped 5 m it
turns the 8.3 m bulb into a few chords: the planned path cuts the corner and the body
leaves the lanelet by up to 0.62 m, without a warning. In
[`src/launcher/autosdv_launch/config/map/lanelet2_map_loader.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/map/lanelet2_map_loader.param.yaml):

| Key | Shipped | Course |
|---|---|---|
| `lanelet2_map_loader.ros__parameters.center_line_resolution` | 5.0 | 0.5 |

The launch file sets this file with a `<let>`, so no launch argument can override it:
edit the file. Measured at 0.5: the body stays within 0.15 m of the bulb, the turn takes
18–19 s at the bulb's 2 km/h, and the car's footprint spans 2.6–3.1 m of the 4 m area.
Tips:

- Draw a bulb with a center-line radius of 0.9 m or more. The fastest real U-turn on
  this course, 11.3 s, used 1.2 m at 1 m/s.
- An explicit `centerline` drawn in the lanelet2 map is honoured instead
  (`use_waypoints: true` in the same file).

### Obstacle: Stop Margin, or Pass

The stock stop holds the car's front 5 m from the box
(`stop_planning.stop_margin` in
[`src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop.param.yaml)).
That is why the box goes 10 m into the 20 m straight. For a margin that suits a 1:10 car:

| Key | Shipped | Course |
|---|---|---|
| `stop_planning.stop_margin` | 5.0 | 1.0 |
| `stop_planning.terminal_stop_margin` | 3.0 | 0.5 |
| `stop_planning.min_behavior_stop_margin` | 3.0 | 0.5 |

Measured: the front stops 0.86 m from the box, after creeping the last 0.45 m. On the
car, autonomous emergency braking (`longitudinal_offset_margin` 1.0) limits how far this
can go down.

To **pass** the box instead, use the avoidance values of
[Planning Recipes](../guides/customizing/planning-recipes.md) with one more key in
[`src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml):

| Key | Shipped | Course |
|---|---|---|
| `resample_interval_for_output` | 4.0 | 0.5 |

Without it, avoidance registers the box about 78 m ahead and publishes a path resampled
every 4 m over the winding parking section; the planning validator rejects it ("yaw angle
varies too fast") and the car ends in an emergency stop after the parking line. With it,
a box 0.2 m left of the center passes with 0.09 m to spare, which is less than the car's
localization error: on the real car, stop rather than pass.

### Speed: Lanelet Limits

The speed section is two lanelet limits: 3.6 km/h on the bump (339), then the fast
straight (380), and the goal at its end gives the slow-down. At the shipped 10.8 km/h
(exactly 3.0 m/s) the 17.5 m straight is too short to reach it: the peak is 2.91 m/s.
Set lanelet 380's `speed_limit` to 12 in `lanelet2_map.osm`, or in Vector Map Builder:
the peak becomes 3.15 m/s with the car's own 1.0 m/s² acceleration limit.

On the real car two caps come first, and the simulator has neither:

- The [overall speed limit](../guides/customizing/planning-recipes.md#speed-layers)
  refuses anything above 10 km/h (2.78 m/s). Over it, launch with `use_speed_limit:=false`,
  and the lanelet limits are all that holds the car.
- The car's motor is far weaker than the simulator's: real runs on this course reached
  2.5–2.7 m/s at 10–12 km/h. Read a simulator peak as an upper bound.

## Step 3: Full-Course Run

The parking, U-turn and speed edits together, the obstacle at its stock margin, one goal
and one engagement, measured with the same scoring the real course used:

| | Simulator | Real car, Team 1 |
|---|---|---|
| Autonomous | 135 s, one engagement | 162 s, one engagement |
| Parking | 0.99 m right of the lane, 3.0 s wait | stop in the bay, 3.7 s wait |
| U-turn | 18.2 s, 2.6 m wide | 17.1 s |
| Obstacle | stop 5.6 m from the box center, stock margin | stop 2.0 m from the box |
| Speed | 3.16 m/s peak | 2.72 m/s peak |
| Score | 75 / 75 | 73.9 / 75 |

`just map check-lanelet` reports this map as failed, and both reasons are expected: it
checks for a closed loop (this course is open) and for limits of 10 km/h or less (380 is
10.8).

## Step 4: Replay the Real Recording

The simulator skipped sensing and localization. The recording puts them back: the real
car's LiDAR, IMU and wheel speed, replayed against the same point cloud map:

```bash
just map replay car_b data/indoor-course-run/map data/indoor-course-run/bag
```

It seeds the pose at the map origin, where the lap starts, and writes a localization
report when the bag ends:

```
Localization: data/indoor-course-run/bag_replay_<stamp>
  duration_s         160.0
  localized_share    1.0
  nvtl_median        3.101
  nvtl_min           1.938
  nvtl_gate          2.0
  scan_to_map        {'scans': 289, 'median_m': 0.1759, 'p90_m': 0.3335, 'points_on_map': 1.0}
```

NDT holds the pose for the whole lap, and the scans sit within 0.18 m of the map's
surfaces at the median. [Localization Diagnostics](../guides/localization-diagnostics.md)
explains each number.

## Troubleshooting

| Symptom | Cause |
|---|---|
| The car never stops for the box | the simulator was started without `enable_object_recognition:=true` |
| Emergency stop after the parking line, with avoidance on | `resample_interval_for_output` still 4.0 |
| The car cuts the U-turn bulb | `center_line_resolution` still 5.0 |
| An edit has no effect | parameter files load at start-up: restart `just sim rc` |

## Related

- [13. Route Planning and Autonomous Driving](13-ndt-lap.md) and
  [14. Obstacle Detection and Stopping](14-stop-for-an-obstacle.md): the procedure on the car
- [Planning Recipes for Small Lanes](../guides/customizing/planning-recipes.md): speed,
  U-turns, parking and avoidance values in more depth
- [Datasets and Rosbags](../running/datasets.md): the course recording beside the others
