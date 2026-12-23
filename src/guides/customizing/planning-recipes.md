# Planning Recipes for Small Lanes

Four Autoware mechanisms cover most of what a project asks of the planner on a small
car: changing speed, turning round, parking at the side, and getting past an obstacle.
For each, this page gives the mechanism and its file, how AutoSDV's
shipped values behave in 1 m lanes, the parameter changes that worked, and the pitfalls.

!!! note "Tested in simulation, not on the car"
    Every value here was tested in simulation with AutoSDV's
    [RC planning files](settings.md#rc-planning-files), at 3-5 km/h, on the example map below and on a straight test
    lane. They are a starting point for your own tests, not values tuned for a car.

Each recipe names the file to edit. They are in two places, and
[Setting Resolution](settings.md#rc-planning-files) says why:

| file | folder |
|---|---|
| `velocity_smoother`, `trajectory_checker`, `goal_planner` `.param.yaml` | [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning), the car's own values (a submodule) |
| `obstacle_stop`, `static_obstacle_avoidance` `.param.yaml` | [`src/launcher/autosdv_launch/config/planning/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning), Autoware's values |

Parameters are read when a node starts: edit, then restart the stack. `ros2 param set` on a running node changed the
result for some parameters and not for others; do not rely on it.

## Example Map

A round trip of an indoor corridor: leave the start mark, drive the north corridor to its
far end, turn round, come back to a goal beside the start. Lanes are 1.0 m wide, one way.

<div class="grid" markdown>

![The example map over its point cloud](../../figures/guides/customizing/example-map.webp)

![The example map in RViz with a route](../../figures/guides/customizing/example-map-route.webp)

</div>

| lanelet | what | turn |
|---|---|---|
| 1041 | out: east along the north side of the corridor, 15 m | straight |
| 1044 | the U-turn at the far end, radius 0.9 m | right |
| 1047 | back: west along the south side, toward the start | straight |

Draw your own the same way, in [Vector Map Builder](../../tutorial/vector-map-builder.md) on
your own point cloud, as in [Tutorial 11](../../tutorial/11-build-the-map.md).

## Speed Layers

**Mechanism.** The speed the car is asked to drive is the minimum of three limits, which
the velocity smoother then turns into a profile respecting acceleration, jerk and
curvature limits:

| layer | where it is set | when it applies |
|---|---|---|
| per-lanelet `speed_limit` | the map (`lanelet2_map.osm`) | at launch |
| overall limit | [`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml), `max_speed_kmh` (at most 10), published on `/planning/scenario_planning/max_velocity_default` | within about a second of saving |
| velocity smoother | `velocity_smoother.param.yaml` | at launch |

`autosdv.launch.yaml` starts the overall limit's node (off with `use_speed_limit:=false`). The
planning simulator and the RC simulator do not, so there only the lanelet limits and RViz
cap the speed.

A velocity limit set from RViz also lands on `max_velocity_default`; the speed-limit node
adopts it and keeps publishing it until the YAML file next changes, when the file wins
again.

![Speed layers over one run](../../figures/guides/customizing/speed-layers.webp)

*One run on the example map, lanelet 1047 set to 4 km/h: the commanded speed follows the
lowest limit, and every change is a ramp.*

| leg | file | RViz | lanelet | commanded |
|---|---|---|---|---|
| out | 3 km/h | - | 10 km/h | 0.83 m/s (3 km/h) |
| out | file changed to 1.5 | - | 10 | 0.42 m/s, settled in about 2 s |
| out | 1.5 | 6 km/h | 10 | 1.67 m/s (6 km/h): RViz overrides |
| back | 1.5 | 6 | 4 | 1.11 m/s (4 km/h): the lanelet is lower |
| back | file changed to 2 | (overridden) | 4 | 0.56 m/s (2 km/h): the file change wins |

**Pitfalls.**

- A speed change is a ramp, not a step: the smoother limits acceleration and jerk.
- The smoother's curve slowdown never triggers at these speeds (`min_curve_velocity`
  2.0 m/s is above any limit you will set), so the car does not slow for a U-turn by
  itself; at 6 km/h it took the turn on the outer edge of the lane. Give tight turns a
  lower lanelet limit.
- Two people setting limits (RViz and the file) is a source of confusion; agree on one.

**Further reading.** Autoware
[velocity_smoother](https://autowarefoundation.github.io/autoware_core/main/planning/autoware_velocity_smoother/);
Y. Shimizu et al., "Jerk Constrained Velocity Planning for an Autonomous Vehicle: Linear
Programming Approach", ICRA 2022; the lanelet
[`speed_limit` tag](https://github.com/autowarefoundation/autoware_lanelet2_extension/blob/main/autoware_lanelet2_extension/docs/lanelet2_format_extension.md).

## Routes, U-Turns and AD API Scripting

**Mechanism.** The mission planner turns a goal (and optional waypoints) into a sequence
of lanelets; everything downstream follows it. On Autoware 1.5.0 the car drives forward
only, so a U-turn is lanelet topology: an outbound lanelet, a U-turn lanelet and a return
lanelet, connected in the map. The car's minimum turning radius is the kinematic bicycle
limit

$$
R = \frac{\text{wheel\_base}}{\tan(\text{max\_steer\_angle})} = \frac{0.319}{\tan 0.349} \approx 0.88\ \text{m}
$$

(`autosdv_vehicle_description/config/vehicle_info.param.yaml`). **Nothing in planning
rejects a U-turn lanelet tighter than that.**

**Shipped behaviour.** On the example map (U-turn of radius 0.9 m) the shipped values drive
the U-turn: both a single-goal route and a route with a waypoint on the return leg
arrived, with no validator or control warning. The steering command saturated at the
car's limit through the turn, and the driven radius was 0.90 m: a 0.9 m U-turn is at
the edge of what the car can do.

![U-turn chords and a too-tight lanelet](../../figures/guides/customizing/uturn-radius.webp)

*Left: with 4 m resampling, the velocity smoother cuts a 0.9 m U-turn into chords. Right:
a 0.7 m lanelet, driven: the car is still limited to about 0.9 m and leaves the lane.*

**Why the resampling interval was changed, and what it teaches.** With Autoware's upstream value the
same route failed: the car drove about 2 m and stopped for good, the diagnostics reported
`planning_validator: trajectory_validation_relative_angle`, and the log said
`planning trajectory yaw angle varies too fast`. The velocity smoother resamples the
trajectory densely for the first 2 s and sparsely beyond, one point every
`sparse_min_interval_distance`, 4 m upstream. Four-metre chords turn a 0.9 m semicircle
into a few segments whose heading jumps by more than the validator's 2.0 rad limit, and
the emergency stop holds the car before the turn. The 90° corners of a corridor loop
survive 4 m chords; a 180° turn does not.

The lesson generalises: **a value sized for a full-size car can break a small car in a
way that surfaces in a different module from the one at fault.**

| file | parameter | Autoware | AutoSDV |
|---|---|---|---|
| `velocity_smoother.param.yaml` | `sparse_min_interval_distance` | 4.0 | 0.5 (marked `AutoSDV rc:`) |

Turning off the check instead (`trajectory_checker.param.yaml`,
`trajectory_checker.relative_angle.enable: false`) also lets the car through, but it
removes a safety check rather than the cause.

**Pitfalls.**

- On a copy of the map with a 0.7 m U-turn the car never moved until
  `post_sparse_min_interval_distance` was also lowered (1.0 to 0.2); it then arrived
  but, still limited to about 0.9 m, ran wide with part of its body about 0.2 m outside
  the lane, with no warning. Check the turn radius on paper before you draw it.
- The goal must lie in a lanelet *before* the start's lanelet on the route (one goal per
  lap); on a round trip, put it on the return lanelet.
- The trajectory checker's curvature limit (1.2) never fired in these tests; it is not
  what stops a too-tight turn.

**Scripting a route.** Everything RViz does is an AD API service, so a run can be
repeated exactly:

```bash
# 1. initial pose (empty request: the pose initializer estimates it; or pass a pose)
ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization "{}"
# 2. route: goal (and waypoints) in the map frame; yaw as quaternion z = sin(yaw/2), w = cos(yaw/2)
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute "{}"
ros2 service call /api/routing/set_route_points autoware_adapi_v1_msgs/srv/SetRoutePoints \
  "{header: {frame_id: map}, option: {allow_goal_modification: false},
    goal: {position: {x: X, y: Y, z: 0.0}, orientation: {z: QZ, w: QW}}, waypoints: []}"
# 3. engage
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"
```

Replace `X`, `Y`, `QZ`, `QW` with numbers; the [ladder's](debugging.md#engage-failure-ladder)
state topics say when each step has taken effect. For Python,
[`scripts/testing/rc_sim/smoke.py`]([[ autosdv_src ]]/scripts/testing/rc_sim/smoke.py) makes the route and engage calls and waits on the
state topics.

**Further reading.** F. Poggenhans et al., "Lanelet2: A high-definition map framework for
the future of automated driving", ITSC 2018; J. Kong et al., "Kinematic and dynamic
vehicle models for autonomous driving control design", IV 2015; Autoware
[MPC lateral controller](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_mpc_lateral_controller/).

## Road-Side Parking

**Mechanism.** The goal planner module of the behaviour path planner
(`goal_planner.param.yaml`) searches for a pull-over goal near the requested
one and plans a shift to it. It searches **only when the route request allows goal
modification**:

| how you set the goal | `allow_goal_modification` | result |
|---|---|---|
| RViz "2D Goal Pose" | false | a fixed goal: the path ends exactly at your pose |
| RViz route tool (`/rviz/routing/rough_goal`, in AutoSDV's RViz layout) | true | the goal planner searches for a pull-over goal |
| `/api/routing/set_route_points` | as you set it in `option` | either |

No `road_shoulder` lanelet is needed. The pull-over side is `parking_policy:
"left_side"`.

**Shipped behaviour in 1 m lanes.** With goal modification allowed, the shipped values
find **no goal candidate and the car never leaves the start**
(`/planning/planning_factors/goal_planner` reports `no goal candidate`):
`margin_from_boundary` 0.75 m from the left bound plus the car's 0.333 m width ends
outside a 1.0 m lane.

**Changes that worked.**

| `goal_planner.param.yaml` | shipped | tested |
|---|---|---|
| `goal_planner.goal_search.margin_from_boundary` | 0.75 | 0.05 |
| `goal_planner.pull_over.lane_departure_check_expansion_margin` | 0.2 | 0.0 |
| `goal_planner.goal_search.max_lateral_offset` | 1.0 | 0.3 |
| `goal_planner.goal_search.lateral_offset_interval` | 0.5 | 0.1 |
| `goal_planner.goal_search.goal_search_interval` | 2.0 | 0.5 |

With these, a round trip with the goal beside the start parked 0.28 m toward the wall,
0.17 m before the requested goal, and arrived. The margin must be at least
`lane_departure_check_expansion_margin`, or no path is found. With the shipped
`max_lateral_offset` 1.0 and interval 0.5, the second row of candidates lies right of the
centre line, and the planner chose one of them 4.2 m early, on the wrong side and short.
In every run the car stopped 0.30-0.33 m short of the path's end (the longitudinal
controller's smooth stop), with a lateral error of at most 0.02 m.

**The cheapest alternative.** If all you need is to stop beside the wall, give a fixed
goal about 0.28 m off the centre line toward it: the path ends there and no goal-planner
tuning is needed.

**Pitfalls.**

- For about 3 s after the route is set the module reports `no path candidate` or
  `dynamic object risk` before it decides; the car sometimes waited about 10 s after
  engaging before it moved.
- Reverse and freespace parking are off in the RC planning files: the car cannot reverse on
  Autoware 1.5.0, and parallel parking into a tight slot needs reversing.

**Further reading.** Autoware
[goal_planner](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_goal_planner_module/);
J. A. Reeds, L. A. Shepp, "Optimal paths for a car that goes both forwards and
backwards", Pacific J. Math., 1990; D. Dolgov et al., "Path Planning for Autonomous
Vehicles in Unknown Semi-structured Environments", IJRR, 2010.

## Obstacle Avoidance

**Mechanism.** Two modules compete for a stopped object in the lane:

- **static obstacle avoidance** (behaviour path planner) shifts the path sideways around
  it: `static_obstacle_avoidance.param.yaml`;
- **obstacle stop** (motion velocity planner) stops the car in front of anything in the
  path: `obstacle_stop.param.yaml`.

With `perception_preset:=lidar_only`, a box on the floor is a LiDAR cluster classified
`UNKNOWN`, so the avoidance module's `unknown` settings apply.

!!! note "How the box was simulated is not recorded"
    How the box reached planning in these tests was not recorded, so repeat a test before
    you rely on its numbers. The RC simulator publishes an empty object list unless it is
    told otherwise:

    ```bash
    just sim rc map:=MAP_DIR enable_object_recognition:=true
    ```

    Then place a dummy object in RViz. A dummy car or pedestrian is judged by the margins
    of its own class, not by the `unknown` ones below.

**Shipped behaviour in 1 m lanes.** No shift: **obstacle stop stops the car first**,
about `stop_margin` (5 m) before the box. The avoidance module's margins for unknown
objects plus its drivable-area margins leave no room to shift in a 1 m lane.

![Stock stop versus tuned shift](../../figures/guides/customizing/avoid-shift.webp)

*A 0.3 m box 0.2 m left of the centre line: with the shipped values the car stops 5 m
before it (red); with the values below it shifts right and passes (green).*

**Changes that worked** (0.3 m box, its centre 0.2 m left of the centre line, 1.0 m lane):

| file | parameter | shipped | tested |
|---|---|---|---|
| `static_obstacle_avoidance.param.yaml` | `avoidance.target_object.unknown.lateral_margin.soft_margin` | 0.5 | 0.1 |
| same | `avoidance.target_object.unknown.lateral_margin.hard_margin` | -0.2 | 0.05 |
| same | `avoidance.target_object.unknown.lateral_margin.hard_margin_for_parked_vehicle` | -0.2 | 0.05 |
| same | `avoidance.avoidance.lateral.soft_drivable_bound_margin` | 0.3 | 0.05 |
| same | `avoidance.avoidance.lateral.hard_drivable_bound_margin` | 0.3 | 0.05 |
| same | `avoidance.avoidance.longitudinal.nominal_avoidance_speed` | 8.33 | 1.0 |
| `obstacle_stop.param.yaml` | `obstacle_stop.stop_planning.stop_margin` | 5.0 | 1.0 |
| same | `obstacle_stop.stop_planning.terminal_stop_margin`, `min_behavior_stop_margin` | 3.0 | 0.5 |
| same | `obstacle_stop.obstacle_filtering.lateral_margin.nominal.unknown` | 0.3 | 0.02 |

With these the car shifted right 7.5 m before the box, passed it with about 0.09 m of
clearance, returned to the centre and arrived. Without `nominal_avoidance_speed` 1.0 the
return shift is about 25 m long, sized for a 30 km/h car. Without the obstacle-stop
lateral margin, obstacle stop still blocks the shifted path.

**Pitfalls.**

- **No avoidance within 20 m of the goal.** An object closer than
  `avoidance.target_filtering.object_check_goal_distance` (20 m) to the route's goal is
  never an avoidance target; obstacle stop handles it. On a one-goal lap the goal is just
  behind the start, so the last 20 m avoid nothing. Lowering it to 2 m was not enough:
  the return shift must also end `avoidance.avoidance.return_dead_line.goal.buffer` (3 m)
  before the goal. Place obstacles early in the route, or split the lap into two routes.
- **A neighbour lane changes everything.** With a same-direction lane on the left sharing
  the boundary, the *shipped* margins worked and the car moved 0.44 m into the
  neighbour; without a neighbour, they stopped.
- 0.09 m of clearance in simulation is very little on a real car whose pose error is a
  few centimetres; measure your localization error before you trust it.
- `ros2 param set` changed the avoidance margins live; the same on the obstacle-stop
  parameters did not move the stop. Relaunch to be sure.

**Further reading.** Autoware
[static_obstacle_avoidance](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/),
[path shifter design](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/docs/behavior_path_planner_path_generation_design/),
[obstacle_stop](https://autowarefoundation.github.io/autoware_core/main/planning/motion_velocity_planner/autoware_motion_velocity_obstacle_stop_module/);
M. Werling et al., "Optimal trajectory generation for dynamic street scenarios in a
Frenét Frame", ICRA 2010.

The published Autoware documentation follows Autoware's `main` branch, not 1.5.0: read it
for concepts, and take parameter names and defaults from the 1.5.0 files.
