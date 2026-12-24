# 13. Route Planning and Autonomous Driving

Put the car on the start mark, tell Autoware where it is, give it one goal, and press
**Auto**: it localizes with NDT against the map from [Tutorial 11](11-build-the-map.md),
plans round the loop, and drives a lap by itself, operated exactly as Autoware is on a
full-size vehicle.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../figures/labs/lab3/auto-lap-phone.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../figures/labs/lab3/auto-lap-phone.webm" type="video/webm">
  </video>
  <figcaption>The car on an autonomous lap of the corridor loop: nobody is steering.</figcaption>
</figure>

| | |
|---|---|
| **You need** | the map folder from Tutorial 11 (check passing) and a good localization report from Tutorial 12; the car; **a second person on the transmitter**, ready to take over |
| **Time** | one session on the car; each lap is two minutes |
| **Builds on** | [On the Vehicle](../running/on-the-vehicle.md), [NDT Tuning](../guides/ndt-tuning.md), [Minimum Risk Manoeuvre](../guides/mrm.md) |

!!! danger "Who stops the car"
    Someone holds the transmitter for every autonomous run and switches to manual the
    moment anything looks wrong. Never reach onto the loop to catch a moving car.

## Simulator Rehearsal

First drive the loop in the [RC simulator](../guides/rc-simulator.md): the same planning
settings and the car's own vehicle interface, with no sensors or localization to go
wrong.

```bash
just sim rc map:=$HOME/maps/corridor
```

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../figures/labs/lab3/psim-lap.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../figures/labs/lab3/psim-lap.webm" type="video/webm">
  </video>
  <figcaption>A lap of the example loop in simulation (4× speed): initial pose on the start, one goal 1 m behind it, Auto.</figcaption>
</figure>

1. **Initial pose.** The simulator places the car on the map origin, facing +x. If your
   loop leaves the start mark another way, use **2D Pose Estimate**: press on the origin
   and drag in the start direction. The panel reads **Localization | Initialized**.
2. **2D Goal Pose**: press on the loop about **1.0 m behind the car**, in the lanelet
   before the start's, and drag the way of travel. The route runs round the whole loop;
   the panel reads **Routing | Set**.
3. **Auto**. The car drives the loop and stops at the goal. If it does not move, set the
   goal about 0.3 m further back and press Auto again.

=== "Initial pose"
    ![2D Pose Estimate on the start](../figures/labs/lab3/psim_1_initial_pose.webp)
=== "Goal"
    ![2D Goal Pose 1 m behind the start: the route round the loop](../figures/labs/lab3/psim_2_goal_pose.webp)
=== "Auto"
    ![Auto: the car drives the loop](../figures/labs/lab3/psim_3_auto.webp)

!!! note "What the rehearsal does not show"
    The simulator has no perception, so a lane drawn too close to a wall still drives
    perfectly here. It also has no overall speed limit; the car drives at the lanelet
    limits.

## Lap Procedure on the Car

1. **Check both batteries** and place the car, still, on the start mark.
2. **Terminal 1: launch Autoware on your map.** Keep the quotes: `just launch` takes all
   launch arguments as one.

    ```bash
    just launch "vehicle_id:=my_car map_path:=$HOME/maps/corridor localization_preset:=indoor pose_source:=ndt use_ntrip:=false"
    ```

    `my_car` is your car's instance folder; see [Sensor Bring-up](08-bring-up-sensors.md) or
    [On the Vehicle](../running/on-the-vehicle.md).

    RViz opens with it when the terminal has a display.

3. **Terminal 2: start recording the lap**, before setting the initial pose. The bag goes
   to `rosbags/run_<date>_<time>`.

    ```bash
    just map record --vehicle-id my_car --kind run --map $HOME/maps/corridor
    ```

4. **2D Pose Estimate**: press at the car's position and drag in the start direction the
   loop check named. Wait for **Localization | Initialized** and the LiDAR scan lying on
   the map's walls.
5. **2D Goal Pose** about **1.0 m behind the car**, in the lanelet before the start's,
   dragged the way of travel. The panel reads **Routing | Set** and the route runs round
   the whole loop. Press **Auto**. The car drives the loop and stops at the goal.

    If the car does not move after Auto, set the goal about 0.3 m further back and press
    Auto again. If **Auto** is greyed out, `just tool preflight` in another terminal
    names what blocks it.

6. **Stop the recording first.** Once the car has stopped, Ctrl-C terminal 2 and wait for
   the recorder to exit; only then Ctrl-C terminal 1. Stopping Autoware first loses the
   end of the lap.

![RViz during an autonomous lap: the route round the loop, the LiDAR scan on the walls](../figures/labs/lab3/rviz-corridor.webp)

!!! warning "One recorder only"
    On ROS 2 Humble every `ros2 bag record` is the node `/rosbag2_recorder`. A second
    recorder of any kind makes Autoware's duplicated-node check report an ERROR that
    keeps **Auto** unavailable.

## Indoor Launch Settings

Beside the car, the launch takes four arguments:

| argument | why |
|---|---|
| `map_path:=` | your map folder instead of the default map |
| `localization_preset:=indoor` | localization settings for a small indoor place, below |
| `pose_source:=ndt` | Autoware's built-in NDT, the matcher the indoor settings were measured with; the default is the CUDA one |
| `use_ntrip:=false` | no GNSS corrections indoors |

The **indoor preset** (`config/localization/indoor/` of `autosdv_launch`) fixes stock
settings that fail in a corridor:

| what it changes | the stock behaviour it replaces |
|---|---|
| NDT's `required_distance`, 10 m to 3 m | scans whose farthest point is nearer are skipped; a cropped corridor scan reaches about 5 m, so *every* scan was skipped |
| NDT's input: 0.2 m voxels and 3000 points | the stock 0.5 m voxel left NDT about 180 points from a Robin-W scan in a 2 m corridor |
| the map filter loads the whole map | the stock dynamic loader crashed on a small map, taking the point-cloud container down |

**The planning settings need no argument.** With `vehicle_model:=autosdv_vehicle`, which
every AutoSDV car uses, the launch loads small-car planning files from the vehicle
package; with Autoware's stock files, a goal just behind the start counts as *arrived*
the moment you press Auto. The simulator loads the same files.

!!! note "The stack needs perception"
    Behaviour planning waits for the occupancy grid and emergency braking for the
    obstacle cloud, so `launch_perception:=false` drives nowhere.

## Speed Limit

On each lanelet the car drives at the lower of the lanelet's own `speed_limit` and an
**overall limit** read from
[`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml):

```yaml
max_speed_kmh: 3.0
```

Keep 3 km/h until the car laps reliably, then raise it in steps: edit and save, and the
stack applies it **within a second, without a restart**. A value above 10 km/h or not a
positive number is refused and the previous limit stays; the `autosdv_speed_limit`
node's log in play_launch's web UI says which. NDT's error grows with speed, first in
the corners, where each scan is swept over 0.1 s of turning but placed with one pose.
Lanelet limits are read at startup; after changing the map, restart.

## Lap Review

The run bag holds the localization output and the map, so the report of
[Tutorial 12](12-localize-on-the-map.md#step-4-localization-report) works on it directly:

```bash
ros2 run autosdv_map_tools localization_report rosbags/run_20261127_101500
```

For the driving, open the bag in PlotJuggler (`just tool plotjuggler`):

| question | topic |
|---|---|
| how fast, and for how long | `/vehicle/status/velocity_status` |
| did the car stay in autonomous mode | `/api/operation_mode/state` |
| was there an emergency stop | `/api/fail_safe/mrm_state` |
| why did planning slow or stop the car | `/api/planning/velocity_factors` |

The bag **cannot** show a collision or a takeover on the transmitter (the operation mode
stays autonomous); whoever holds the transmitter notes those. Keep every bag: comparing
laps is how tuning is judged. A lap started on the start mark replays against the map
like the mapping bag:

```bash
just map replay my_car $HOME/maps/corridor rosbags/run_20261127_101500
```

## Drive Tuning

Autoware's planning and control parameters were set for road vehicles. Before touching
one, check the loop's design ([Tutorial 11](11-build-the-map.md#loop-design)) and the map:
a wall the map does not hold is seen as an obstacle. Then:

| what the car does | where to look |
|---|---|
| stops, or will not start, with a wall or object ahead or close beside the lane | `obstacle_stop.param.yaml`: `stop_margin` (5.0 m), `lateral_margin` (0.3 m) |
| slows beside walls | `obstacle_slow_down.param.yaml`: `min_lat_margin`, `max_lat_margin` |
| emergency stop; the panel's *MRM Behavior* reads `emergency_stop` | `autonomous_emergency_braking.param.yaml`: `expand_width`, `longitudinal_offset_margin`, `collision_keeping_sec`; `control_validator.param.yaml`: `max_distance_deviation` (1.0 m) |
| judged out of its lane near the border | `lane_departure_checker.param.yaml`: `footprint_margin_scale`, `footprint_extra_margin`, but first, the lanelet's width |
| crawls through corners, hesitates pulling away | `velocity_smoother.param.yaml` (small-car file): `lateral_acceleration_limits`, `min_curve_velocity`, `engage_velocity` |
| weaves, or cuts corners | `mpc.param.yaml`: `mpc_weight_lat_error`, `mpc_weight_heading_error`, `mpc_weight_steering_input` |
| loses its position, or the pose lags the car | the files in `config/localization/indoor/`: `resolution`, `max_iterations`, `required_distance`, NDT's input files. See [NDT Tuning](../guides/ndt-tuning.md) |
| moves in pulses for a minute after every stop | not Autoware: the car's speed controller is untuned and sits between the ESC's hold and start PWM. Tune it: [Tuning & Testing](../guides/vehicle-control/tuning-and-testing.md) |

The files are in two places:

- **small-car files**, seven planning files that differ from Autoware's:
  [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning),
  whose README says why each changed. The same-named files in
  [`src/launcher/autosdv_launch/config/planning/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning) are not read on the car;
- **everything else**: [`src/launcher/autosdv_launch/config/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config), laid out like Autoware's
  `autoware_launch/config/`.

Change one value at a time, restart the stack (files are read at startup), and judge it
by a recorded lap. AutoSDV's [`docs/guides/planning-rc-tuning.md`]([[ autosdv_src ]]/docs/guides/planning-rc-tuning.md) lists the
parameters behind each kind of stop.

!!! warning "Not a tuning"
    The emergency checks protect the car and the corridor. A value that in effect
    disables one is not a tuning.

## Troubleshooting

| symptom | probable cause, or remedy |
|---|---|
| **Auto** never becomes available | a second bag recorder is running, the car is not localized, or the goal lies in the start's own lanelet; `just tool preflight` names the cause |
| *The vehicle is not stopped* on 2D Pose Estimate | Autoware needs the wheel speed at zero for 3 s; wait, with the car still |
| The car does not move after Auto | set the goal ~0.3 m further back; check it is in the lanelet *before* the start's |
| The scan sits beside the walls; NVTL low | the initial pose was dragged the wrong way (check the start direction), or the pose was set before NDT had a scan |
| The car stops metres before nothing | a wall or pillar inside the planner's margins: redraw the loop down the middle, then `obstacle_stop` |
| Emergency stops shortly after pulling away | tracking error over `max_distance_deviation`, or AEB seeing a wall; see the tuning table |
| The end of the lap is missing from the bag | Autoware was stopped before the recorder |
