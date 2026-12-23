# 14. Obstacle Detection and Stopping

Put a cardboard box in the lane of your loop and let the car find it: the LiDAR sees it,
Autoware's perception turns the points into an object, and the planner stops the car in
front of it. Nothing in this chapter is written for AutoSDV; it is Autoware's own
obstacle pipeline, the one a full-size vehicle runs, with the margins it ships with and
the reasons to change them on a 1:10 car.

| | |
|---|---|
| **You will** | follow an object from point cloud to stop, rehearse the stop in the RC simulator on your own map, check that the box is detected, stop the car in front of it, measure the stop distance, tune the margins |
| **You need** | the map folder and the loop that drove a lap in [chapter 13](13-ndt-lap.md); the car; a cardboard box; a tape measure; **a second person on the transmitter** |
| **Time** | an hour at the desk, then one session on the car |
| **Builds on** | [chapter 2](02-planning-simulation.md) (dummy objects), [chapter 11](11-build-the-map.md), [chapter 13](13-ndt-lap.md), [Presets](../guides/presets.md), [Engage and Drive Debugging](../guides/customizing/debugging.md) |

!!! danger "The obstacle is never a person"
    Use a soft, light object: an empty cardboard box. Never a person, a hand or a foot,
    and never an object you would mind the car hitting, because the first runs are
    exactly the ones where detection may fail. Keep the overall speed limit at its
    shipped 3 km/h, and have someone on the transmitter for every autonomous run, ready
    to switch to manual.

!!! note "What has been tested"
    The whole chain, from LiDAR points to the stop, has been seen working on car A's
    simulated twin only. Nobody has recorded it on a real car yet, so treat every
    distance in this chapter as something to measure, not as a promise.

## Step 1: Object-to-Stop Pipeline

The car stops for a box because five stages agree that it is there and in the way:

![From LiDAR points through obstacle segmentation, clustering, tracking and prediction to obstacle_stop in the motion velocity planner, which outputs a trajectory with speed 0 before the box; AEB in control reads the obstacle segmentation cloud directly](../figures/diagrams/obstacle-stop.webp)

**Obstacle segmentation** keeps the points that are neither ground nor part of the map.
Three settings decide what survives:

| setting | value | file | effect |
|---|---|---|---|
| `non_ground_height_threshold` | 0.10 m | `config/perception/obstacle_segmentation/ground_segmentation/ground_segmentation.param.yaml` | points lower than this above the ground are ground |
| `margin_max_z` | 1.0 m | same | obstacles are kept up to `vehicle_height` (0.262 m) plus this, 1.26 m |
| `distance_threshold` | 0.5 m | `config/localization/indoor/pointcloud_map_filter.param.yaml` (`localization_preset:=indoor` loads it) | points this close to the map are dropped: what the map holds is never an obstacle |

Paths starting `config/` are under [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch). Both ground settings
are AutoSDV's changes to Autoware's file. With Autoware's own values only points between
0.20 and 0.262 m survived, and on car A's simulated twin a 1.7 m box went undetected
([`docs/known-config-defects.md`]([[ autosdv_src ]]/docs/known-config-defects.md), section 11, in the AutoSDV repository). The price of the
lower ground threshold may be a false stop at a kerb or a door sill; watch for it.

**Clustering and tracking.** The `lidar_only` perception preset, the default, has no
neural detector that works at this scale: CenterPoint is trained on roof-mounted LiDARs
of full-size cars. The clusters themselves go to the tracker, so a box arrives at the
planner as an object of class `UNKNOWN` on `/perception/object_recognition/objects`. The
preset's comments say why (`config/perception/preset/lidar_only_preset.yaml`).

**The stop.** The motion velocity planner's `obstacle_stop` module looks for objects in
the band the car will sweep: the car's footprint along the trajectory, widened by a
lateral margin on each side. For an object in that band it puts a stop point
`stop_margin` before it, measured from the car's front. Its settings are in
`obstacle_stop.param.yaml`, in the folder

```text
config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/
```

The values are Autoware 1.5.0's own. AutoSDV changes seven planning files for its cars
(`autosdv_vehicle_description/config/planning/`, see its [`README.md`]([[ autosdv_src ]]/README.md)), and the obstacle
margins are not among them:

| parameter | shipped | meaning |
|---|---|---|
| `stop_planning.stop_margin` | 5.0 m | where the car stops, before the object |
| `stop_planning.terminal_stop_margin` | 3.0 m | the same when the stop is near the goal; may not exceed `stop_margin` |
| `obstacle_filtering.lateral_margin.nominal.unknown` | 0.3 m | how far beside the footprint an `UNKNOWN` object still counts as in the path |
| `obstacle_filtering.check_outside.unknown` | false | an `UNKNOWN` object outside the band is ignored, never predicted to cut in |
| `stop_planning.object_type_specified_params.unknown.limit_min_acc` | -1.2 m/s² | the hardest braking the module plans for an `UNKNOWN` object |

Its neighbour `obstacle_slow_down` ignores `UNKNOWN` objects entirely
(`obstacle_filtering.object_type.unknown: false` in `obstacle_slow_down.param.yaml`, same folder),
so a real box beside the lane neither slows nor stops the car.

**Why the car stops rather than steering round.** Autoware's static obstacle avoidance
(behaviour path planner) would shift the path sideways around a parked object. In a
1 m lane its margins for `UNKNOWN` objects and the drivable area leave no room, so
`obstacle_stop` acts first. That was measured in simulation only, see
[Planning Recipes, Obstacle avoidance](../guides/customizing/planning-recipes.md#obstacle-avoidance).

**A second, independent check.** Control's autonomous emergency braking (AEB) reads the
raw obstacle cloud (`use_pointcloud_data: true` in
`config/control/autoware_autonomous_emergency_braking/autonomous_emergency_braking.param.yaml`)
and triggers an emergency stop if the predicted path runs into points. With a 5 m
`stop_margin` the planner stops the car long before AEB has a reason to act.

## Step 2: Simulator Rehearsal

Use the [RC simulator](../guides/rc-simulator.md) of [chapter 13](13-ndt-lap.md) on your
map, with object recognition switched on. By default the simulator publishes an empty
object list, so a dummy object never reaches `obstacle_stop`; the argument changes that:

```bash
just sim rc map:=$HOME/maps/corridor enable_object_recognition:=true
```

`$HOME/maps/corridor` is the map folder of [chapter 11](11-build-the-map.md). The simulator loads the same planning files as the car, so the one-goal lap of
chapter 13 works here too. One thing differs: the 3 km/h overall limit does not run
here, so the car drives at the speed limits of your lanelets.

1. The car appears at the map origin, facing +x. If your loop leaves the start mark in
   another direction, set a **2D Pose Estimate** there first. Then set the
   **2D Goal Pose** 1 m behind the start, as in chapter 13.
2. **2D Dummy Pedestrian** (or **2D Dummy Car**) in the lane on the first straight,
   then **Auto**.

The car should drive towards the dummy and stop in front of it, about `stop_margin`
(5.0 m as shipped) before it.

**See the stop point.** The simulator's RViz layout already shows it: a wall appears
across the lane where the car will come to rest, from the *PlanningFactor(ObstacleStop)*
display. Move the dummy (drag it with the same tool, or place a new one) and watch the
wall follow it. The layout used on the car has no such display. Add it there with
**Add**, **By topic**, then the marker array

```text
/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop/virtual_walls
```

Then ask the planner which module is holding the car:

```bash
ros2 topic echo /api/planning/velocity_factors
```

Two differences from the real box to keep in mind: a dummy pedestrian or car has a
class, so `obstacle_slow_down` also reacts to one placed beside the lane, which a real
`UNKNOWN` box does not; and its footprint is a full-size road user's.

!!! note "Not yet measured"
    `enable_object_recognition` has not been tried with a dummy object on an indoor map.
    If no stop appears, check that `/perception/object_recognition/objects` lists the
    dummy (`ros2 topic echo --once`). As a fallback, try the planning simulator on your
    map, `just sim planning map_path:=$HOME/maps/corridor`, where object recognition is on by default.

## Step 3: Detection Check

Before the car drives anywhere near the box, check perception with the car standing
still. Place the car on the loop, then:

1. **Terminal 1:** the launch of chapter 13, with your car's instance:

    ```bash
    just launch "vehicle_id:=car_b map_path:=$HOME/maps/corridor localization_preset:=indoor pose_source:=ndt use_ntrip:=false"
    ```

    then **2D Pose Estimate** until the panel reads **Localization | Initialized**. The
    compare-map filter needs the car localized: until then the walls are obstacles too.
2. Set no goal. Put the box in the lane, 2-3 m ahead of the car, at least 0.5 m away from
   any wall.
3. **Terminal 2:**

    ```bash
    ros2 topic hz /perception/object_recognition/objects
    ros2 topic echo --once /perception/object_recognition/objects
    ```

    The list holds one object for the box: `classification` with `label: 0` (`UNKNOWN`),
    a position in the map frame in `kinematics.initial_pose_with_covariance`, and its
    size in `shape.dimensions`. In RViz the object appears as a marker on the box.

If the list is empty, follow the box back up the pipeline, one topic at a time:

| topic | what it tells you |
|---|---|
| `/perception/obstacle_segmentation/pointcloud` | the box's points survived the ground filter and the map comparison |
| `/perception/object_recognition/detection/objects` | the clustering made an object of them |
| `/perception/object_recognition/tracking/objects` | the tracker kept it |

**What the LiDAR can see from the car's height.** The box has to put points into the
band between 0.10 and 1.26 m above the ground, more than 0.5 m from anything the map
holds. If your map holds the floor, the lowest part of the box lies close to the floor's
points and may be dropped by the map comparison as well, so a tall box is detected more
easily than a flat one. The Robin-W of cars B and C sees a 120° wedge ahead, so a box beside the car
or behind it is invisible. Measure your own limits rather than trusting a size:

- **range**: walk the box away along the lane and note where the object disappears;
- **near limit**: bring it towards the car and note where it disappears again;
- **height**: try a lower box, and find the smallest one that is reported steadily.

Note the three in your log; they decide how close to a corner you may put the box.

## Step 4: Real Obstacle Stop

Choose a straight leg with at least 8 m of lane before the box, so the car is up to
speed and the 5 m `stop_margin` lies on the straight, and the box more than 0.5 m from
any wall.

1. With the box **not yet** on the loop, start as in chapter 13: the launch of Step 3,
   then the recorder in a second terminal, then **2D Pose Estimate**:

    ```bash
    just map record --vehicle-id car_b --kind run --map $HOME/maps/corridor
    ```

    The bag, `rosbags/run_<date>_<time>`, holds the LiDAR, the trajectory,
    `/api/planning/velocity_factors` and `/api/fail_safe/mrm_state`.
2. Put the box in the lane at the chosen place. Check in RViz that it shows as an object.
3. **2D Goal Pose** about 1.0 m behind the start, as for a lap, then **Auto**.
4. The car drives the loop, reaches the straight, slows and stops in front of the box.
   The transmitter person takes over at once if it does not slow by the time it is 3 m
   from the box.
5. **Measure** with the tape: from the car's front bumper to the face of the box.
6. Take the box away **only when the transmitter person is ready**: the planner no
   longer sees anything in the way, and the car drives on by itself. Let it finish the
   lap, or switch to manual.
7. Ctrl-C the recorder first, then the launch.

Do it three times and write the distances down. Expect them near the 5.0 m
`stop_margin`, possibly a few tenths of a metre more: at a goal the car stops about
0.3 m short because of the longitudinal controller's smooth stop
(`autosdv_vehicle_description/config/planning/README.md`), and an obstacle stop may end
the same way. On car A's simulated twin, driving at 1.95 m/s, `obstacle_stop` engaged
10 m before a 1.7 m tall box and the car halted 6.0 m short of it
([`docs/guides/isaac-twin.md`]([[ autosdv_src ]]/docs/guides/isaac-twin.md)). No measurement on a real car is recorded yet; yours is the
first number for your car.

At 3 km/h (0.83 m/s) braking at the module's -1.2 m/s² takes about 0.3 m, so the margin,
not the braking, decides where the car ends up.

## Step 5: Stop and Lateral Margins

5 m is a car's length on a city street; on a 1:10 car it is most of a corridor leg, and
a box that close to a corner may put the stop point in the curve. Two parameters in
`obstacle_stop.param.yaml` (Step 1 names the folder) are worth tuning. Every vehicle
model launched from your clone reads this file, the simulators included:

**`stop_margin`** (5.0 m). Lower it in steps, for example 3.0, then 2.0, then 1.0, and
repeat Step 4 at each value. `terminal_stop_margin` and `min_behavior_stop_margin`
(3.0 m) may not exceed `stop_margin`, so lower them with it: the planning recipes used
1.0 m and 0.5 m in the simulator. Stop lowering before the measured stop distance gets
close to your localization error and the AEB's own reach: AEB keeps
`longitudinal_offset_margin` (1.0 m) to points in the path, and when the planner stops
the car inside that distance AEB triggers an emergency stop, which the panel shows as
*MRM Behavior* `emergency_stop`.

**`lateral_margin.nominal.unknown`** (0.3 m). The car is 0.333 m wide
(`wheel_tread` 0.263 m plus two 0.035 m overhangs in `vehicle_info.param.yaml`), so with
0.3 m on each side the band it checks is about 0.93 m wide: almost exactly a 1 m lane.
Anything inside the lane stops the car; a box just outside it does not. Lower the
margin only for a reason, for example a narrow passage with an object you mean to pass;
raise it if the car's tracking error puts it closer to the lane edge than the margin
assumes.

After each edit restart the launch; no rebuild is needed. Parameter files are read at
start-up, and a `ros2 param set` on the obstacle-stop parameters did not move the stop in the planning
recipes' tests. Change one value at a time and keep each run's bag, so you can compare
`/api/planning/velocity_factors` across them.

!!! warning "Not a tuning"
    Setting a margin so small that the car stops against the box, or turning AEB off
    so it stops interrupting, disables a safety check. The box is cardboard; the next
    obstacle may not be.

## Step 6 (optional): Obstacle Avoidance

Making the car shift sideways past the box is a change to the static obstacle avoidance
module's margins, together with a much
smaller `stop_margin` and obstacle-stop lateral margin so the stop does not block the
shifted path. The values that worked, measured in simulation in 1 m lanes,
and the pitfalls (no avoidance within 20 m of the goal, so not on the last part of a
one-goal lap) are in
[Planning Recipes, Obstacle avoidance](../guides/customizing/planning-recipes.md#obstacle-avoidance).
They were tested in simulation only; the clearance there was about 9 cm, which a real
car's localization error can eat.

![Stock stop versus tuned shift](../figures/guides/customizing/avoid-shift.webp)

*From the planning recipes: with the shipped values the car stops 5 m before a 0.3 m
box (red); with the tuned values it shifts and passes (green).*

## Troubleshooting

| symptom | probable cause, or remedy |
|---|---|
| No object on `/perception/object_recognition/objects`, box in plain view | the box lies within 0.5 m of a wall or other map points, or below 0.10 m; follow the topics in Step 3 back to the first one that is empty |
| Walls and corners show as objects | the car is not localized, or the map misses that part of the wall; see [chapter 11](11-build-the-map.md) and [chapter 12](12-localize-on-the-map.md) |
| A dummy object does nothing in the simulator | `just sim rc` was started without `enable_object_recognition:=true` (Step 2) |
| The car drives into the box | stop it with the transmitter; check detection (Step 3) before the next run, and check the perception preset is `lidar_only` (the default): only it hands the clusters to the tracker |
| The car stops, but much further from the box than `stop_margin` | the box sits at the start of a curve, or the stop point fell near the goal (`terminal_stop_margin`); move the box to the middle of a straight |
| *MRM Behavior* reads `emergency_stop` at the box | AEB acted: `stop_margin` is below what AEB keeps, or the car arrived too fast; `ros2 topic echo /api/fail_safe/mrm_state` |
| The car stops for nothing on a straight | an object only perception sees: a bag, a chair leg, a person beside the lane; `ros2 topic echo /api/planning/velocity_factors` names `obstacle_stop`, the RViz objects show where |
| The car never drives on after the box is removed | another module still holds it; run `just tool preflight`, which names the first check that fails |
| An edited margin changes nothing | the stack was not restarted, or you edited the copy under `/opt/autoware`, which AutoSDV does not read |

## Results

The car now does what the main path set out to build: it localizes against its own map,
plans round its own lanes, drives the loop by itself and stops for what is in the way,
all with Autoware's built-in modules and parameters you can read and change.
[Chapter 15](15-integration-test.md) tests all of it together on a four-stage course,
in the simulator.

From here, [Customizing AutoSDV](../guides/customizing/index.md) covers changing the
stack itself: settings and where each comes from, debugging a car that will not drive,
plugging in your own perception or pose estimator, and the planning recipes for speed,
U-turns, parking and avoidance in small lanes. The add-on
[chapter 16](16-aruco-waypoint-pursuit.md) leaves Autoware's built-in planning: it
localizes with ArUco markers and follows waypoints with pure pursuit.
