# 14. Obstacle Detection and Stopping

Put a cardboard box in the lane of your loop and let the car find it: the LiDAR sees it,
Autoware's perception turns the points into an object, and the planner stops the car in
front of it. This is Autoware's own obstacle pipeline, with its shipped margins and the
reasons to change them on a 1:10 car.

| | |
|---|---|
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
    The chain from LiDAR points to the stop has been seen working only on the digital
    twin in Isaac Sim, not yet recorded on a real car: measure every distance here yourself.

## Step 1: Object-to-Stop Pipeline

The car stops for a box because five stages agree that it is there and in the way:

![From LiDAR points through obstacle segmentation, clustering, tracking and prediction to obstacle_stop in the motion velocity planner, which outputs a trajectory with speed 0 before the box; AEB in control reads the obstacle segmentation cloud directly](../figures/diagrams/obstacle-stop.webp)

**Obstacle segmentation** keeps the points that are neither ground nor part of the map:

| setting | value | file | effect |
|---|---|---|---|
| `non_ground_height_threshold` | 0.10 m | `config/perception/obstacle_segmentation/ground_segmentation/ground_segmentation.param.yaml` | points lower than this above the ground are ground |
| `margin_max_z` | 1.0 m | same | obstacles are kept up to `vehicle_height` (0.262 m) plus this, 1.26 m |
| `distance_threshold` | 0.5 m | `config/localization/indoor/pointcloud_map_filter.param.yaml` (`localization_preset:=indoor` loads it) | points this close to the map are dropped: what the map holds is never an obstacle |

Paths starting `config/` are under [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch). Both ground settings
are AutoSDV's changes. Autoware drops ground points below 0.20 m and crops obstacles at
the vehicle height, 0.262 m on this car, so only a 6 cm slice of anything on the road
survived: a 1.7 m box on the digital twin left two points and was never detected
([`docs/known-config-defects.md`]([[ autosdv_src ]]/docs/known-config-defects.md), section 11; the tracker setting
below was the other half of that miss). The lower ground threshold may cause a false
stop at a kerb or a door sill.

**Clustering and tracking.** The default `lidar_only` preset has no neural detector that
works at this scale (CenterPoint is trained on roof-mounted LiDARs of full-size cars), so
the clusters go straight to the tracker and a box reaches the planner as an `UNKNOWN`
object on `/perception/object_recognition/objects`. This needs
`use_multi_channel_tracker_merger:=false`, which the preset sets: with Autoware's `true`,
the tracker reads only CenterPoint and the clusters reach nothing
(`config/perception/preset/lidar_only_preset.yaml` explains why).

**The stop.** The motion velocity planner's `obstacle_stop` module looks for objects in
the band the car will sweep: its footprint along the trajectory, widened by a lateral
margin on each side. For an object in that band it puts a stop point `stop_margin`
before it, measured from the car's front. Its settings are in
`obstacle_stop.param.yaml`, in the folder

```text
config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/
```

The values are Autoware 1.5.0's own; AutoSDV's seven changed planning files
(`autosdv_vehicle_description/config/planning/`, see its [`README.md`]([[ autosdv_src ]]/README.md)) do not include them:

| parameter | shipped | meaning |
|---|---|---|
| `stop_planning.stop_margin` | 5.0 m | where the car stops, before the object |
| `stop_planning.terminal_stop_margin` | 3.0 m | the same when the stop is near the goal; may not exceed `stop_margin` |
| `obstacle_filtering.lateral_margin.nominal.unknown` | 0.3 m | how far beside the footprint an `UNKNOWN` object still counts as in the path |
| `obstacle_filtering.check_outside.unknown` | false | an `UNKNOWN` object outside the band is ignored, never predicted to cut in |
| `stop_planning.object_type_specified_params.unknown.limit_min_acc` | -1.2 m/s² | the hardest braking the module plans for an `UNKNOWN` object |

`obstacle_slow_down` ignores `UNKNOWN` objects entirely
(`obstacle_filtering.object_type.unknown: false` in `obstacle_slow_down.param.yaml`, same
folder), so a real box beside the lane neither slows nor stops the car.

**Why the car stops rather than steering round.** In a 1 m lane, the static obstacle
avoidance module's margins for `UNKNOWN` objects leave no room to shift the path, so
`obstacle_stop` acts first (measured in simulation; see
[Planning Recipes, Obstacle avoidance](../guides/customizing/planning-recipes.md#obstacle-avoidance)).

**A second, independent check.** Control's autonomous emergency braking (AEB) reads the
raw obstacle cloud (`use_pointcloud_data: true` in
`config/control/autoware_autonomous_emergency_braking/autonomous_emergency_braking.param.yaml`)
and triggers an emergency stop if the predicted path runs into points. With a 5 m
`stop_margin` the planner stops the car long before that.

## Step 2: Simulator Rehearsal

Run the [RC simulator](../guides/rc-simulator.md) of [chapter 13](13-ndt-lap.md) on your
map with object recognition on; by default it publishes an empty object list, so a dummy
object never reaches `obstacle_stop`:

```bash
just sim rc map:=$HOME/maps/corridor enable_object_recognition:=true
```

The simulator loads the car's planning files, so chapter 13's one-goal lap works here,
but without the 3 km/h overall limit: the car drives at the lanelet limits.

1. The car appears at the map origin, facing +x. If your loop leaves the start mark in
   another direction, set a **2D Pose Estimate** there first. Then set the
   **2D Goal Pose** 1 m behind the start, as in chapter 13.
2. **2D Dummy Pedestrian** (or **2D Dummy Car**) in the lane on the first straight,
   then **Auto**.

The car should stop about `stop_margin` (5.0 m as shipped) before the dummy. If no stop
appears, check that `/perception/object_recognition/objects` lists the dummy
(`ros2 topic echo --once`); as a fallback, try the planning simulator,
`just sim planning map_path:=$HOME/maps/corridor`, where object recognition is on by
default.

**See the stop point.** In the simulator's RViz layout the *PlanningFactor(ObstacleStop)*
display draws a wall across the lane where the car will rest; move the dummy and the wall
follows. On the car's layout, add it with **Add**, **By topic**, then the marker array

```text
/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop/virtual_walls
```

Then ask the planner which module is holding the car:

```bash
ros2 topic echo /api/planning/velocity_factors
```

Unlike the real box, a dummy has a class, so `obstacle_slow_down` also reacts to one
beside the lane, and its footprint is a full-size road user's.

## Step 3: Detection Check

Check perception with the car standing still before it drives near the box. Place the car
on the loop, then:

1. **Terminal 1:** the launch of chapter 13, with your car's instance:

    ```bash
    just launch "vehicle_id:=my_car map_path:=$HOME/maps/corridor localization_preset:=indoor pose_source:=ndt use_ntrip:=false"
    ```

    then **2D Pose Estimate** until the panel reads **Localization | Initialized**. Until
    the car is localized, the compare-map filter treats the walls as obstacles too.
2. Set no goal. Put the box in the lane, 2-3 m ahead of the car, at least 0.5 m from any
   wall.
3. **Terminal 2:**

    ```bash
    ros2 topic hz /perception/object_recognition/objects
    ros2 topic echo --once /perception/object_recognition/objects
    ```

    The list holds one object for the box: `classification` with `label: 0` (`UNKNOWN`),
    a position in the map frame in `kinematics.initial_pose_with_covariance`, and its
    size in `shape.dimensions`. In RViz the object appears as a marker on the box.

If the list is empty, follow the box back up the pipeline:

| topic | what it tells you |
|---|---|
| `/perception/obstacle_segmentation/pointcloud` | the box's points survived the ground filter and the map comparison |
| `/perception/object_recognition/detection/objects` | the clustering made an object of them |
| `/perception/object_recognition/tracking/objects` | the tracker kept it |

**What the LiDAR can see.** The box must put points between 0.10 and 1.26 m above the
ground, more than 0.5 m from anything the map holds. If the map holds the floor, the box's
lowest part may be dropped too, so a tall box is detected more easily than a flat one.
A Robin-W sees only a 120° wedge ahead, so a box beside or behind a Robin-W car is
invisible. Measure your own limits:

- **range**: walk the box away along the lane and note where the object disappears;
- **near limit**: bring it towards the car and note where it disappears again;
- **height**: find the lowest box that is reported steadily.

Log all three; they decide how close to a corner you may put the box.

## Step 4: Real Obstacle Stop

Choose a straight with at least 8 m of lane before the box, so the car is up to speed and
the 5 m `stop_margin` lies on the straight, and the box more than 0.5 m from any wall.

1. With the box **not yet** on the loop, start as in chapter 13: the launch of Step 3,
   the recorder in a second terminal, then **2D Pose Estimate**:

    ```bash
    just map record --vehicle-id my_car --kind run --map $HOME/maps/corridor
    ```

    The bag, `rosbags/run_<date>_<time>`, holds the LiDAR, the trajectory,
    `/api/planning/velocity_factors` and `/api/fail_safe/mrm_state`.
2. Put the box in the lane at the chosen place. Check in RViz that it shows as an object.
3. **2D Goal Pose** about 1.0 m behind the start, as for a lap, then **Auto**.
4. The car drives the loop, reaches the straight, slows and stops in front of the box.
   The transmitter person takes over at once if it has not slowed by 3 m from the box.
5. **Measure** with the tape: from the car's front bumper to the face of the box.
6. Take the box away **only when the transmitter person is ready**: the car then drives
   on by itself. Let it finish the lap, or switch to manual.
7. Ctrl-C the recorder first, then the launch.

Do it three times and write the distances down. Expect them near the 5.0 m `stop_margin`,
possibly a few tenths more, since the longitudinal controller's smooth stop ends about
0.3 m short at a goal (`autosdv_vehicle_description/config/planning/README.md`). The digital
twin, at 1.95 m/s, halted 6.0 m short of a box
([`docs/guides/isaac-twin.md`]([[ autosdv_src ]]/docs/guides/isaac-twin.md)). At 3 km/h, braking at -1.2 m/s² takes about 0.3 m, so the margin,
not the braking, decides where the car ends up.

## Step 5: Stop and Lateral Margins

On a 1:10 car, 5 m is most of a corridor leg, and a box near a corner may put the stop
point in the curve. Two parameters in `obstacle_stop.param.yaml` (folder in Step 1) are
worth tuning; every vehicle model launched from your clone reads this file, the
simulators included:

**`stop_margin`** (5.0 m). Lower it in steps, for example 3.0, 2.0, then 1.0, repeating
Step 4 at each. `terminal_stop_margin` and `min_behavior_stop_margin` (3.0 m) may not
exceed `stop_margin`, so lower them with it (the planning recipes used 1.0 m and 0.5 m in
simulation). Stop before the stop distance nears your localization error or AEB's reach:
AEB keeps `longitudinal_offset_margin` (1.0 m) to points in the path, and a planner stop
inside it triggers an emergency stop, shown as *MRM Behavior* `emergency_stop`.

**`lateral_margin.nominal.unknown`** (0.3 m). The car is 0.333 m wide (`wheel_tread`
0.263 m plus two 0.035 m overhangs in `vehicle_info.param.yaml`), so the checked band is
about 0.93 m: almost exactly a 1 m lane. Anything in the lane stops the car; a box just
outside does not. Lower it only to pass an object in a narrow passage; raise it if the
car's tracking error brings it nearer the lane edge than the margin assumes.

Restart the launch after each edit (no rebuild): parameter files are read at startup,
and `ros2 param set` on these parameters did not move the stop. Change one value at a
time and keep each run's bag to compare `/api/planning/velocity_factors`.

!!! warning "Not a tuning"
    Setting a margin so small that the car stops against the box, or turning AEB off
    so it stops interrupting, disables a safety check. The box is cardboard; the next
    obstacle may not be.

## Step 6 (optional): Obstacle Avoidance

To shift past the box, change the static obstacle avoidance module's margins and lower
`stop_margin` and the obstacle-stop lateral margin so the stop does not block the
shifted path. The values that worked in simulation in 1 m lanes, and the pitfalls (no
avoidance within 20 m of the goal, so not on the last part of a one-goal lap), are in
[Planning Recipes, Obstacle avoidance](../guides/customizing/planning-recipes.md#obstacle-avoidance).
The clearance there was about 9 cm, which a real car's localization error can eat.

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

The car now localizes against its own map, plans round its own lanes, drives the loop by
itself and stops for what is in the way, all with Autoware's built-in modules.
[Chapter 15](15-integration-test.md) tests it together on a four-stage course in the
simulator. [Customizing AutoSDV](../guides/customizing/index.md) covers changing the stack
itself, and the add-on [chapter 16](16-aruco-waypoint-pursuit.md) replaces Autoware's
planning with ArUco localization and pure-pursuit waypoint following.
