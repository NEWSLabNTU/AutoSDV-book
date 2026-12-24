# Engage and Drive Debugging

Why a car will not engage, or engages and does not move, and the order to look in. Generic
ROS 2 inspection tools are in [Runtime Inspection](../../concepts/inspecting.md).

## Debugging Loop

A change moves to the next stage only when it works in the previous one; the car is the
slowest place to learn anything.

| stage | command | exercises | cannot show |
|---|---|---|---|
| planning simulator | `just sim planning map_path:=MAP_DIR` | planning and control on your map; no sensors, no GPU | localization, perception, vehicle dynamics |
| [RC simulator](../rc-simulator.md) | `just sim rc map:=MAP_DIR` | the above plus the real vehicle interface and a car model | sensors |
| bag replay | `just map replay my_car MAP_DIR BAG` | localization and perception on recorded data; ends with a localization report | closed-loop driving |
| car | `just launch "vehicle_id:=my_car map_path:=MAP_DIR ..."`, and `just map record --vehicle-id my_car --kind run --map MAP_DIR` in a second terminal | everything | nothing, but slow to iterate |

Both simulators load the car's own planning files, so a planning change shows there first.
Neither starts the [overall speed limit](planning-recipes.md#speed-layers).

`just map replay` uses `localization_preset:=indoor pose_source:=ndt use_gnss:=false`; if
the car ran with other settings, add them after the bag (`pose_source:=cuda_ndt`). A
recording that does not start at the map's origin needs its start pose:
`SEED_POSE="1.0 -0.5 3.14" just map replay ...`.

**Record every car run**, to reproduce failures at your desk, with only one
`ros2 bag record` at a time (see the symptoms below).

## Tools

| tool | use |
|---|---|
| play_launch web UI, `http://<car>:8081` | every node's state, logs and resource use; parameters a node never declared; restarts a node you kill |
| `play_log/latest/node/<name>/{out,err,cmdline}` | a node's output and command line after the fact |
| `just tool preflight` | walks the ladder below on the running stack, PASS / WARN / FAIL with a hint per step; exits 1 on any FAIL; read-only. `--window 5` samples rates for 5 s instead of 3 |
| `just tool rviz` | RViz with AutoSDV's layout |
| `just tool tui` | terminal monitor of localization, route, mode, pose, speed and NDT; can initialize, route and engage from poses in [`scripts/testing/drive/poses.json`]([[ autosdv_src ]]/scripts/testing/drive/poses.json) |
| `just tool plotjuggler` | plot topics against time |
| [`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization) | NDT diagnostics, live and offline; its [`README.md`]([[ autosdv_src ]]/README.md) says what each number means |
| AutoSDV's [`docs/guides/mrm_troubleshooting.md`]([[ autosdv_src ]]/docs/guides/mrm_troubleshooting.md) | emergency stops (MRM): causes and a log-reading workflow |

![The play_launch web UI](../../figures/guides/customizing/play-launch-webui.webp)

*The play_launch web UI's Health tab, including parameters a launch file set that the node
never declared, the usual sign of a misspelt key.*

## Engage Failure Ladder

When AUTO stays grey, or the car is in AUTONOMOUS but does not move, run
`just tool preflight` in a second terminal, on the car, a simulator or a replay.

![just tool preflight output](../../figures/guides/customizing/preflight.webp)

*An engaged car that does not move: the MRM step names the planning validator rejecting
a trajectory, the [U-turn chord problem](planning-recipes.md#routes-u-turns-and-ad-api-scripting).*

**Fix the first FAIL**; the ones below are usually its consequences. By hand, in a terminal
opened in your clone:

| # | requirement | check | expected |
|---|---|---|---|
| 1 | localization initialized | `ros2 topic echo --once /api/localization/initialization_state` | `state: 3` (INITIALIZED) |
| 2 | a route is set | `ros2 topic echo --once /api/routing/state` | `state: 2` (SET) |
| 3 | autonomous mode available | `ros2 topic echo --once /api/operation_mode/state` | `is_autonomous_mode_available: true` |
| 4 | no emergency | `ros2 topic echo --once /system/fail_safe/mrm_state` | `state: 1` (NORMAL); mirrored on `/api/fail_safe/mrm_state` |
| 5 | Autoware's state | `ros2 topic echo --once /autoware/state` | `4` (WAITING_FOR_ENGAGE) before AUTO, `5` (DRIVING) after; `1`-`3`: initializing, no route, still planning |
| 6 | planning produced a valid trajectory | `ros2 topic hz /planning/scenario_planning/trajectory`; `ros2 topic echo --once /planning/planning_validator/validation_status` | publishing; validation passes |
| 7 | speed limit above zero | `ros2 topic echo --once /planning/scenario_planning/max_velocity_default` | your limit in m/s |
| 8 | nothing is holding the speed at 0 | `ros2 topic echo /api/planning/velocity_factors` | names the module stopping the car, if any |
| 9 | control is not blocked | `ros2 topic echo --once /control/control_validator/validation_status`; AEB in `play_log/latest/node/autonomous_emergency_braking/err` | passes; no AEB trigger |
| 10 | commands reach the vehicle | `ros2 topic hz /control/command/control_cmd` | publishing steadily, non-zero |

When step 3 fails, `ros2 topic echo --once /system/operation_mode/availability` shows
which mode is unavailable, and the web UI which nodes are not running. A goal in the
start's lanelet never becomes available: put it in the lanelet *before* the start's
("one goal per lap" in the [RC planning files](settings.md#rc-planning-files)' `README.md`).

## Symptoms, Causes and Checks

| symptom | usual cause | check |
|---|---|---|
| a launch argument has no effect | misspelt name, or an include sets it explicitly | read the node's entry in a `play_launch dump` ([Settings](settings.md#loaded-parameter-inspection)) |
| an edited planning file has no effect | the `autosdv_launch` copy of an RC planning file was edited | [RC Planning Files](settings.md#rc-planning-files) |
| MRM toggles, or EMERGENCY soon after start | the EKF's pose input times out: NDT absent or too slow | `ros2 topic hz /localization/pose_twist_fusion_filter/pose` |
| MRM as soon as AUTO is pressed | no route, or no initial pose | ladder steps 1-2 |
| AUTO unavailable although localized and routed | two `ros2 bag record`, both named `/rosbag2_recorder`, trip the duplicated-node check | `ros2 node list \| grep rosbag2_recorder` |
| AUTO unavailable with `launch_perception:=false` | behaviour planning waits for the occupancy grid; AEB waits for the obstacle cloud | `ros2 topic hz /perception/occupancy_grid_map/map`; keep perception on |
| car stops metres before a wall or a person | an obstacle margin sized for a full-size car | `ros2 topic echo /api/planning/velocity_factors`; [Planning Recipes](planning-recipes.md) |
| no node starts on a workstation | `net.core.rmem_max` too small for the DDS profile | `sysctl net.core.rmem_max` |
| a second terminal sees no topics | different middleware | `echo $RMW_IMPLEMENTATION` in both; enter the clone so direnv sets it |
| car stops for good soon after engaging on a U-turn route; diagnostics name `trajectory_validation_relative_angle` | sparse velocity-smoother resampling turns the U-turn into chords (fixed in the RC planning files, not with another `vehicle_model`) | [U-turns](planning-recipes.md#routes-u-turns-and-ad-api-scripting) |
| steering weak, turns wider than planned | the default `tire_angle_to_steer_ratio` saturates the servo at 0.05 rad; each car needs its measured value in `actuator.param.yaml` | AutoSDV's [`docs/known-config-defects.md`]([[ autosdv_src ]]/docs/known-config-defects.md) §8 |
| a parameter edit has no effect on a running stack | parameters are read at start-up | restart the stack (the speed-limit file is the one exception) |

Sensor and installation symptoms, such as a ZED that hangs or engines rebuilt on every
launch, are in [Sensor Troubleshooting](../sensor-integration/troubleshooting.md) and the
installation page's [Troubleshooting](../../getting-started/installation/recommended.md#troubleshooting).
