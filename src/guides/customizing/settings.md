# Setting Resolution

A parameter a node uses travels from a command line or a file through several launch
files before the node reads it. This page shows that path in AutoSDV, the places a
setting can be changed, which one wins, and how to prove which value a node loaded. The
layout of the launch files is in
[Launch Files and Configuration](../../concepts/launch-files.md).

## Launch Tree

`just launch` starts [`src/launcher/autosdv_launch/launch/autosdv.launch.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/launch/autosdv.launch.yaml). Its include
tree:

```
autosdv.launch.yaml
├─ individual_params/config/$(vehicle_id)/autosdv.preset.yaml     the car's defaults
├─ config/localization/preset/$(localization_preset)_preset.yaml  default "default"
├─ config/perception/preset/$(perception_preset)_preset.yaml      default "lidar_only"
├─ launch/autoware.launch.xml                                     Autoware, composed by AutoSDV
│   ├─ tier4_vehicle_launch vehicle.launch.xml                    vehicle interface
│   └─ launch/components/
│       ├─ tier4_system_component.launch.xml                      diagnostics, MRM
│       ├─ tier4_map_component.launch.xml                         lanelet2 + point-cloud map
│       ├─ tier4_sensing_component.launch.xml                     sensors, preprocessing
│       ├─ tier4_localization_component.launch.xml                NDT / CUDA NDT / MCL, EKF
│       ├─ tier4_perception_component.launch.xml                  detection, tracking, occupancy grid
│       ├─ tier4_planning_component.launch.xml                    behaviour + motion planning
│       ├─ tier4_control_component.launch.xml                     MPC, PID, AEB, validators
│       └─ tier4_autoware_api_component.launch.xml                the AD API (/api/...)
├─ autosdv_speed_limit node                                       overall speed cap (use_speed_limit)
└─ autosdv_system_monitor                                         web monitor (launch_system_monitor)
```

Paths are relative to [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch) unless a package is named. The
`components/` files choose which parameter file each Autoware module reads.

## The `autoware_launch` Fork

`autosdv_launch` is a fork of Autoware 1.5.0's `autoware_launch`. Its `config/` and
`launch/` hold every upstream file at the same sub-path, so the stack never reads
`/opt/autoware/1.5.0/share/autoware_launch`, and a page of the Autoware documentation that
names a file under `autoware_launch/config/` names the file to edit under
[`src/launcher/autosdv_launch/config/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config).

| kind of file | how to recognise it |
|---|---|
| unchanged | byte for byte the installed file |
| changed by AutoSDV | the first line names the upstream file and what changed |
| AutoSDV only | no upstream file at that path, for example `config/localization/indoor/` |

`scripts/launch/diff-autoware-launch.sh --check-headers` lists the files of each kind. It
fails when an upstream file is missing or a changed file has no such first line.

!!! note "Two pairs of similar names"
    `launch/logging_simulator.launch.yaml` is AutoSDV's replay launch;
    `launch/logging_simulator.launch.xml` is the copy of Autoware's. The car's launch is
    `autosdv.launch.yaml`; `autoware.launch.xml` is the file it includes.

## Setting Layers

Find the first row that reaches your parameter, and change it there.

| layer | example | how to change it |
|---|---|---|
| **1.** launch argument | `pose_source:=ndt`, `perception_preset:=lidar_only`, `use_speed_limit:=false` | on the `just launch` command line |
| **2.** parameter-file argument | `ndt_param_file`, `cuda_ndt_param_file`, `ndt_voxel_grid_param_file`, `pointcloud_map_filter_param_path`, `speed_limit_config` | write your own YAML file and pass its path |
| **3.** RC planning file | `velocity_smoother.param.yaml`, `goal_planner.param.yaml` ([seven files](#rc-planning-files)) | edit it in `autosdv_vehicle_description/config/planning/` |
| **4.** any other Autoware parameter file | `obstacle_stop.param.yaml`, `mpc.param.yaml` | edit it in `src/launcher/autosdv_launch/config/` ([steps](#parameter-file-edits)) |

Two more places hold values of one kind only:

- **Per car:** `vehicle_id:=car_b` selects
  [`src/param/autoware_individual_params/individual_params/config/car_b/`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config/car_b): calibration,
  actuator PWM points, speed controller and preset. Change it only for a measured,
  car-specific reason.
- **Vehicle geometry:** `vehicle_info.param.yaml` in `autosdv_vehicle_description/config/`,
  read by planning, control and the actuator.

### Precedence

An argument takes the first value it is given, in this order:

1. the command line;
2. the car's preset, `autosdv.preset.yaml` (`sensor_suite`, `use_gnss`, `vehicle_model`,
   `sensor_model`);
3. the localization or perception preset;
4. the default in `autosdv.launch.yaml`.

So `localization_preset:=indoor` selects the indoor NDT files, and an `ndt_param_file:=`
on the same command line still replaces one of them.

## RC Planning Files

Autoware's planning values are sized for a full-size car. The seven files that a 1/10-scale
car needs changed are in
[`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning), at the
sub-path they have in `autosdv_launch/config/planning/`:

| file | what AutoSDV changes |
|---|---|
| `mission_planner.param.yaml` | arrival overshoot 2.0 to 0.2 m, so a goal just behind the start is not reached at once |
| `behavior_path_planner.param.yaml` | path interval 2.0 to 0.5 m; path length behind the car 5.0 to 0.2 m |
| `goal_planner.param.yaml` | parking manoeuvres that reverse are off |
| `start_planner.param.yaml` | pull-outs that reverse are off, and the module itself is not started |
| `path_optimizer.param.yaml` | no stop when the path is judged outside the drivable area |
| `velocity_smoother.param.yaml` | far-ahead resampling interval 4.0 to 0.5 m |
| `trajectory_checker.param.yaml` | curvature limit 1.0 to 1.2, for the car's 0.88 m turning radius |

Each changed line is marked `AutoSDV rc:`, and the folder's [`README.md`]([[ autosdv_src ]]/README.md) gives the reason
for each.

**The vehicle model selects them.** For each of the seven, the planning component takes
the file of the package `<vehicle_model>_description` if it has one, else the one in
`autosdv_launch/config/`:

| `vehicle_model` | used by | planning files |
|---|---|---|
| `autosdv_vehicle` (default) | the cars, both simulators, the logging simulation | the seven RC files, and `autosdv_launch/config/` for the rest |
| `sample_vehicle` | only when you pass it, for example with an Autoware sample recording | Autoware's values only |

!!! warning "The copy that is not read"
    `autosdv_launch/config/planning/` also holds the seven files, with Autoware's values.
    With `vehicle_model:=autosdv_vehicle`, editing those copies changes nothing.

**Control has no RC files.** The MPC, emergency braking, control validator and lane
departure files in `autosdv_launch/config/control/` hold Autoware's values. One control file
is changed: `trajectory_follower/longitudinal/pid.param.yaml`, where
`enable_keep_stopped_until_steer_convergence` is off, because the car has no steering
sensor to converge.

AutoSDV's [`docs/guides/planning-rc-tuning.md`]([[ autosdv_src ]]/docs/guides/planning-rc-tuning.md) lists the parameters that most often stop or
slow the car indoors, and the file of each.

## Example Trace: `ndt_param_file`

With `localization_preset:=indoor pose_source:=ndt`, NDT's parameter file travels:

1. `config/localization/preset/indoor_preset.yaml` sets `ndt_param_file` to
   `config/localization/indoor/ndt_scan_matcher_builtin.param.yaml`.
2. `autosdv.launch.yaml` forwards it to `autoware.launch.xml`.
3. `autoware.launch.xml` forwards it to
   `components/tier4_localization_component.launch.xml`.
4. That component passes it as `ndt_scan_matcher/ndt_scan_matcher_param_path` to
   `localization.launch.xml` of `tier4_localization_launch` (AutoSDV's fork, in
   [`src/localization/tier4_localization_launch/`](https://github.com/NEWSLabNTU/tier4_localization_launch/tree/42317426ec2721235897c432ab92d5da8bda0de2)).
5. `launch/pose_twist_estimator/ndt_scan_matcher.launch.xml` there hands it to
   Autoware's `autoware_ndt_scan_matcher` launch as `param_file`.
6. The node `/localization/pose_estimator/ndt_scan_matcher` loads it.

The indoor preset also sets `ndt_voxel_grid_param_file` and
`pointcloud_map_filter_param_path`, which `autosdv.launch.yaml` does not forward. They
still work: a launch argument is visible to every nested launch file that declares an
argument of the same name, unless an include in between sets it explicitly. The same rule
has two consequences:

!!! warning "Two ways an argument silently does nothing"
    - **An unknown name is accepted without a word.** `ndt_param_fiel:=...` (a typo)
      produces no error and no warning; the default is used.
    - **An argument an include sets explicitly cannot be overridden from the command
      line.** `tier4_planning_component.launch.xml` sets every planning module's
      parameter path at its include of `planning.launch.xml`, so
      `behavior_path_planner_static_obstacle_avoidance_module_param_path:=...` on the
      command line changes nothing.

Never assume an argument took effect. Check it.

## Loaded Parameter Inspection

**Before running: `play_launch dump`.** It resolves the whole launch tree without starting
anything, and writes every node with its parameters:

```bash
play_launch dump -o tmp/dump.yaml launch autosdv_launch autosdv.launch.yaml \
    vehicle_id:=car_b map_path:=$PWD/data/COSS-map-planning \
    localization_preset:=indoor pose_source:=ndt use_ntrip:=false rviz:=false

node=/localization/pose_estimator/ndt_scan_matcher
sed -n "\#^    $node:#,\#^    /#p" tmp/dump.yaml | grep required_distance
```

Pass the arguments of your own launch, and set `node` to the full node name. The `sed`
line prints that node's entry only. Do not search the whole file: it also repeats every
launch argument you typed, including misspelt ones that reached no node. Take a dump before
and after a change and `diff` the two files to see exactly what moved.

**While running.** `play_launch` writes a log per run, with `play_log/latest/` the
newest. For each node, `play_log/latest/node/<node_name>/` holds `cmdline` (the exact
command, with its `--params-file` arguments), `params_files/`, `out` and `err`. Or ask
the live node:

```bash
ros2 param get /localization/pose_estimator/ndt_scan_matcher \
    score_estimation.converged_param_nearest_voxel_transformation_likelihood
ros2 param dump /localization/pose_estimator/ndt_scan_matcher > tmp/ndt_params.yaml
```

Parameters are read when a node starts: after editing a parameter file, restart the
stack. The one exception is the overall speed limit,
[`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml), which is re-read within a
second of saving.

## Parameter File Edits

### Files in `autosdv_launch`

Example: the static obstacle avoidance module, which
[obstacle avoidance](planning-recipes.md#obstacle-avoidance) needs.

1. Edit the file where it is:

    ```text
    src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml
    ```

2. If the file was unchanged until now, add a first line in this form, with the file's full
   sub-path and what you changed:

    ```yaml
    # autoware_launch config/planning/<sub-path>/static_obstacle_avoidance.param.yaml (1.5.0), AutoSDV: margins for 1 m lanes
    ```

3. Check the header:

    ```bash
    scripts/launch/diff-autoware-launch.sh --check-headers
    ```

4. Restart the stack. With `--symlink-install` no rebuild is needed for an existing file.

The edit applies to every vehicle model.

### Files in the Vehicle Description

Edit one of the seven [RC planning files](#rc-planning-files) in place and mark the line
`AutoSDV rc:`. The folder belongs to the submodule [`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a), so
push the submodule before you record its new pin:
[Submodule Push Order](index.md#submodule-push-order).

To make another planning file specific to the car:

1. Copy it from `autosdv_launch/config/planning/` to the same sub-path under
   `autosdv_vehicle_description/config/planning/`, and edit the copy.
2. In `tier4_planning_component.launch.xml`, add an include of
   `launch/vehicle_param.launch.py` with a new variable name and the file's sub-path, and
   use that variable as the module's `*_param_path` value. The seven existing files show
   the pattern at the top of the component.
3. Rebuild once, because the copy is a new file: `just build`.
4. Confirm with a dump that the node loads the copied values.

### Autoware Upgrades and the Fork

After an Autoware upgrade, run the script of
[The `autoware_launch` Fork](#the-autoware_launch-fork) against the new installation. Copy
the new upstream files in, and apply each changed file's edit to the new upstream version
again; its first line says what the edit is. The RC planning files must be compared by
hand.
