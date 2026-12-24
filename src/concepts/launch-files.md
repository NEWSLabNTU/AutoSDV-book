# Launch Files and Configuration

`just launch vehicle_id:=my_car` starts the whole driving system from one entry launch
file, a launch file per Autoware component, and settings in four places of the
repository. This page maps those files. It assumes the ROS 2 launch basics:
[Launch](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html),
[Substitutions](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Substitutions.html),
[Parameters](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html).

## Entry Point: `autosdv_launch`

Every way of running AutoSDV starts in [`src/launcher/autosdv_launch`]([[ autosdv_src ]]/src/launcher/autosdv_launch), whose `launch/`
folder holds the entry files:

| entry launch file | starts | from |
|---|---|---|
| `autosdv.launch.yaml` | the full stack on a car | `just launch vehicle_id:=...` |
| `logging_simulator.launch.yaml` | the full stack fed from a rosbag | `just coss logging-sim`, [Tutorial 3](../tutorial/03-logging-simulation.md) |
| `planning_simulator.launch.xml` | planning and control with a simple car model | `just sim planning`, [Tutorial 2](../tutorial/02-planning-simulation.md) |
| `mapping.launch.xml` | the sensors alone, for a mapping drive | `just map stack`, [Tutorial 11](../tutorial/11-build-the-map.md) |
| `waypoint_follow.launch.xml`, `waypoint_follow_bench.launch.xml` | AutoSDV's waypoint stack, on the car and on a computer | `just waypoint stack` and `bench`, [Tutorial 16](../tutorial/16-aruco-waypoint-pursuit.md) |

`just launch` runs `play_launch launch autosdv_launch autosdv.launch.yaml` with your
arguments ([why play_launch](../tutorial/06-play-launch.md)).

!!! note "Two files named `logging_simulator`"

    The replay entry point is the `.yaml`. The `.xml` beside it is Autoware's version,
    part of the copy described [below](#component-launch-files), and does not know
    AutoSDV's sensors.

## Launch Tree

![What just launch starts: the include tree of autosdv.launch.yaml](../figures/diagrams/launch-tree.webp)

`autosdv.launch.yaml`, top to bottom:

1. **The car.** `vehicle_id` selects `individual_params/config/<vehicle_id>/` and its
   `autosdv.preset.yaml`, which sets this car's defaults (sensor suite, vehicle and
   sensor model, GNSS).
2. **The presets.** `perception_preset` and `localization_preset` each include a small
   file of argument defaults ([Presets](../guides/presets.md)).
3. **The components.** `autoware.launch.xml` includes one launch file per Autoware
   component.
4. **AutoSDV's additions.** The speed limit (`use_speed_limit`, on by default) and the
   system monitor.

The command line wins over the car's preset and every file:
`just launch "vehicle_id:=my_car pose_source:=ndt"`.

## Component Launch Files

Autoware starts each component with a `tier4_<component>_component.launch.xml` from its
launcher package, `autoware_launch`. AutoSDV carries a copy of that whole package, with
the same files at the same paths under `autosdv_launch/launch/` and
`autosdv_launch/config/`, so look there for what starts or configures a component; the
[Autoware documentation](https://autowarefoundation.github.io/autoware-documentation/main/)
describes the same layout.

- **Changes are marked.** A changed file starts with a comment naming the Autoware file
  and the change; [`scripts/launch/diff-autoware-launch.sh`]([[ autosdv_src ]]/scripts/launch/diff-autoware-launch.sh) lists changed, unchanged and
  added files.
- **The nodes are Autoware's.** Each component file includes a package such as
  `tier4_planning_launch` from `/opt/autoware/1.5.0`, except localization:
  `tier4_localization_launch` is AutoSDV's, in [`src/localization/`]([[ autosdv_src ]]/src/localization), adding `cuda_ndt` and
  `mcl`.
- **Hardware is plugged in by name.** Autoware loads `<sensor_model>_launch` and
  `<vehicle_model>_launch`; the car's preset selects `autosdv_sensor_kit_launch` and
  `autosdv_vehicle_launch`.
- **Planning values follow the vehicle.** For seven planning files, planning looks first
  in `autosdv_vehicle_description/config/planning/` (values for a small car that cannot
  reverse), then in `autosdv_launch/config/planning/`. The first applies whenever
  `vehicle_model` is `autosdv_vehicle`: on every car and in every simulator.

## Configuration Locations

![Where AutoSDV's settings live](../figures/diagrams/config-map.webp)

| place | holds | change it when |
|---|---|---|
| **1** `individual_params/config/<vehicle_id>/` | what differs between cars: preset, sensor calibration, IMU bias, ESC and servo PWM points, speed tuning | you measured this car: [Tutorial 9](../tutorial/09-drive-the-vehicle.md), [Tutorial 10](../tutorial/10-lidar-camera-calibration.md) |
| **2** `autosdv_sensor_kit_launch` | drivers per sensor suite, driver settings, sensor frames | you add or reconfigure a sensor: [Adding a Sensor](../guides/sensor-integration/adding-sensor.md) |
| **3** `autosdv_vehicle_launch` | the vehicle interface, defaults for every car, dimensions, planning values for this size | the hardware changes; or you tune [planning](../guides/customizing/planning-recipes.md) |
| **4** `autosdv_launch/config/` | every Autoware component's settings | you tune the stack: [Setting Resolution](../guides/customizing/settings.md) |
| **5** `/opt/autoware/1.5.0/` | Autoware itself, including the originals of place 4's files | never: change the copy in place 4 |

The per-car folder and the two hardware packages are git submodules; place 4 is in
the AutoSDV repository itself.

## Launch Resolution

Do not guess which file or value won; resolve the launch without running it:

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=my_car pose_source:=mcl -o ./tmp/resolved.yaml
```

The output lists every node and the parameter files it would get.
`ros2 launch autosdv_launch autosdv.launch.yaml --show-args` lists the entry file's
arguments.

## Editing and Rebuilding

The workspace is built with `--symlink-install`, so an edit to an existing `.yaml`,
`.xml` or `.py` takes effect on the next launch. A **new** file (a preset, a config
copy) needs `just build` before ROS sees it.

## Component Containers

Autoware loads many nodes into shared processes, **component containers**, so point
clouds stay in one process
([ROS 2: composition](https://docs.ros.org/en/humble/Tutorials/Intermediate/Composition.html)).
Two consequences:

- Killing a launch by PID leaves containers running as orphans, holding memory and
  GPU. Kill the process group instead (`play_launch` does).
- The CUDA point cloud stages *must* share one container, since they pass GPU
  pointers, not data
  ([CUDA preprocessing chain](../guides/sensor-integration/lidar.md#preprocessing-chain)).

## Next

- [Runtime Inspection](inspecting.md)
- [Autoware Pipeline and Topic Names](autoware-conventions.md)
- [On the Vehicle](../running/on-the-vehicle.md): every launch argument
