# Launch Files and Configuration

One command starts the whole driving system: `just launch vehicle_id:=car_b`. Behind it
is one entry launch file, a launch file per Autoware component, and settings in four
places of the repository. This page is the map of those files, so you know where to look
before you change anything.

It assumes the ROS 2 launch basics (launch files, arguments, parameters,
substitutions); the ROS 2 tutorials teach them:
[Launch](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html),
[Substitutions](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Substitutions.html),
[Parameters](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html).

## Entry Point: `autosdv_launch`

Every way of running AutoSDV starts in one package, [`src/launcher/autosdv_launch`]([[ autosdv_src ]]/src/launcher/autosdv_launch).
Its `launch/` folder holds the entry files:

| entry launch file | starts | from |
|---|---|---|
| `autosdv.launch.yaml` | the full stack on a car | `just launch vehicle_id:=...` |
| `logging_simulator.launch.yaml` | the full stack fed from a rosbag, no drivers, no vehicle | `just coss logging-sim`, [Tutorial 3](../tutorial/03-logging-simulation.md) |
| `planning_simulator.launch.xml` | planning and control with a simple model of the car | `just sim planning`, [Tutorial 2](../tutorial/02-planning-simulation.md) |
| `mapping.launch.xml` | the car's sensors alone, for a mapping drive | `just map stack`, [Tutorial 11](../tutorial/11-build-the-map.md) |
| `waypoint_follow.launch.xml`, `waypoint_follow_bench.launch.xml` | AutoSDV's own waypoint stack, on the car and on a computer | `just waypoint stack` and `bench`, the [add-on chapter](../tutorial/16-aruco-waypoint-pursuit.md) |

`just launch` runs `play_launch launch autosdv_launch autosdv.launch.yaml` with your
arguments ([why play_launch](../tutorial/06-play-launch.md)).

!!! note "Two files named `logging_simulator`"

    The replay entry point is the `.yaml`. The `logging_simulator.launch.xml` beside it is
    Autoware's version, kept as part of the copy described
    [below](#component-launch-files). It does not know AutoSDV's sensors.

## Launch Tree

![What just launch starts: the include tree of autosdv.launch.yaml](../figures/diagrams/launch-tree.webp)

`autosdv.launch.yaml` is read top to bottom:

1. **The car.** `vehicle_id` selects `individual_params/config/<vehicle_id>/` and its
   `autosdv.preset.yaml`, which sets this car's defaults (sensor suite, vehicle and
   sensor model, GNSS).
2. **The presets.** `perception_preset` and `localization_preset` each include a small
   file of argument defaults ([Presets](../guides/presets.md)).
3. **The components.** `autoware.launch.xml` includes one launch file per Autoware
   component.
4. **AutoSDV's additions.** The speed limit (`use_speed_limit`, on by default) and the
   system monitor.

Every value is a default until the command line says otherwise:
`just launch "vehicle_id:=car_b pose_source:=ndt"` wins over the car's preset and over
every file.

## Component Launch Files

Autoware starts each component with a file named `tier4_<component>_component.launch.xml`
from its launcher package, `autoware_launch`. AutoSDV carries its own copy of that whole
package: `autosdv_launch/launch/` and `autosdv_launch/config/` have the same files at the
same paths. So to find what starts a component or which file configures it, look in
`autosdv_launch`; the [Autoware documentation](https://autowarefoundation.github.io/autoware-documentation/main/)
describes the same layout.

- **What AutoSDV changed is marked.** A changed file starts with a comment that names the
  Autoware file and the change. [`scripts/launch/diff-autoware-launch.sh`]([[ autosdv_src ]]/scripts/launch/diff-autoware-launch.sh) lists the changed,
  the unchanged and the added files.
- **The nodes behind the components are Autoware's.** Each component file includes a
  package such as `tier4_planning_launch` from `/opt/autoware/1.5.0`. Localization is the
  exception: `tier4_localization_launch` is AutoSDV's, in [`src/localization/`]([[ autosdv_src ]]/src/localization), because it
  adds `cuda_ndt` and `mcl`.
- **The car's hardware is plugged in by name.** Autoware finds the sensor kit as
  `<sensor_model>_launch` and the vehicle as `<vehicle_model>_launch`; AutoSDV's are
  `autosdv_sensor_kit_launch` and `autosdv_vehicle_launch`, selected by the car's preset.
- **Planning values follow the vehicle.** For seven planning files, the planning component
  first looks in the vehicle's description package,
  `autosdv_vehicle_description/config/planning/`, and falls back to
  `autosdv_launch/config/planning/`. The first holds the values for a small car that cannot
  reverse. They apply whenever `vehicle_model` is `autosdv_vehicle`: on every car and in
  every simulator.

## Configuration Locations

![Where AutoSDV's settings live](../figures/diagrams/config-map.webp)

| place | holds | change it when |
|---|---|---|
| **1** `individual_params/config/<vehicle_id>/` | everything that differs between cars: preset, sensor calibration, IMU bias, ESC and servo PWM points, speed tuning | you measured this car: [Tutorial 9](../tutorial/09-drive-the-vehicle.md), [Tutorial 10](../tutorial/10-lidar-camera-calibration.md) |
| **2** `autosdv_sensor_kit_launch` | which drivers each sensor suite starts, driver settings, sensor frames | you add or reconfigure a sensor: [Adding a Sensor](../guides/sensor-integration/adding-sensor.md) |
| **3** `autosdv_vehicle_launch` | the vehicle interface, defaults for every car, the car's dimensions, planning values for a car this size | the hardware changes, not one car; or you tune [planning](../guides/customizing/planning-recipes.md) |
| **4** `autosdv_launch/config/` | the settings of every Autoware component: presets, NDT, planning, control, system | you tune the stack: [Setting Resolution](../guides/customizing/settings.md) |
| **5** `/opt/autoware/1.5.0/` | Autoware itself: the nodes, their launch packages, and the originals of the files copied into place 4 | never: change the copy in place 4 |

The per-car folder and the two hardware packages are git submodules; place 4 is in
the AutoSDV repository itself.

## Launch Resolution

Do not guess which file or value won. Resolve the launch without running anything:

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=car_b pose_source:=mcl -o ./tmp/resolved.yaml
```

The output lists every node that would start and every parameter file it would get.
`ros2 launch autosdv_launch autosdv.launch.yaml --show-args` lists the arguments the
entry file accepts.

## Editing and Rebuilding

The workspace is built with `--symlink-install`, so `install/` links to your source
files:

- **Editing an existing** `.yaml`, `.xml` or `.py` takes effect on the next launch,
  with no rebuild.
- **Adding a new file** (a preset, a config copy) needs `just build` to create its
  link. Until then ROS does not see it.

## Component Containers

Autoware loads many nodes into shared processes, **component containers**, so point
clouds pass within one process instead of over the network
([ROS 2: composition](https://docs.ros.org/en/humble/Tutorials/Intermediate/Composition.html)).
Two consequences in AutoSDV:

- Killing a launch command by PID leaves containers running as orphans, still
  holding memory and the GPU. Kill the process group instead (`play_launch` does).
- The CUDA point cloud pipeline *requires* its stages to be in one container,
  because they hand each other GPU pointers rather than data. See
  [the CUDA preprocessing chain](../guides/sensor-integration/lidar.md#preprocessing-chain).

## Next

- [Runtime Inspection](inspecting.md): now that it is running
- [Autoware Pipeline and Topic Names](autoware-conventions.md): what the topic names mean
- [On the Vehicle](../running/on-the-vehicle.md): every launch argument
