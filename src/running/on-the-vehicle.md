# On the Vehicle

The command that starts AutoSDV on a car, and every argument it takes. For a guided
first start on a car, follow [Sensor Bring-up](../tutorial/08-bring-up-sensors.md) and
[Vehicle Actuation and Speed Control](../tutorial/09-drive-the-vehicle.md).

## Launch Command

```bash
just launch vehicle_id:=car_b
just launch "vehicle_id:=car_b pose_source:=ndt launch_perception:=false"
```

`vehicle_id` is required and has no default: it names the car, and the cars differ in
their stop PWM. Several arguments go in **one quoted string**, without an `ARGS=` prefix;
the recipe refuses that spelling.

The recipe sources the environment and runs:

```bash
play_launch launch --web-addr 0.0.0.0:8081 autosdv_launch autosdv.launch.yaml [ARGS]
```

It adds `rviz:=false` when `$DISPLAY` is unset. The web UI is on port 8081 and reachable
from other machines on the network.

### `play_launch` vs `ros2 launch`

`play_launch` takes the same package, file and arguments as `ros2 launch`, and stops the
whole process group on Ctrl-C. What it adds, its options, and how to fall back to
`ros2 launch` are in [play_launch](../tutorial/06-play-launch.md).

## Argument Syntax

- Arguments are written `name:=value`, in any order.
- Booleans are lowercase `true` and `false`.
- An empty default (`""`) means "use the sensor suite's value".
- A misspelled argument is accepted silently, and the default is used.

To see what a set of arguments resolves to, without starting any node:

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=car_b pose_source:=mcl -o ./tmp/resolved.yaml
```

Where a setting comes from when several files define it is described in
[Setting Resolution](../guides/customizing/settings.md).

## Launch Arguments

Defaults are those of [`src/launcher/autosdv_launch/launch/autosdv.launch.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/launch/autosdv.launch.yaml).

### Vehicle Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `vehicle_id` | *(required)* | The car: `car_a`, `car_b` or `car_c`, a folder in [`src/param/autoware_individual_params/individual_params/config/`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config) with its calibration, actuator values and preset |
| `vehicle_model` | `autosdv_vehicle` | Vehicle description package prefix. It also selects the planning values: `autosdv_vehicle` carries the small-car ones |
| `sensor_model` | `autosdv_sensor_kit` | Sensor kit description package prefix |

The car's `autosdv.preset.yaml` sets the defaults of `sensor_model`, `vehicle_model`,
`sensor_suite` and `use_gnss`. The command line overrides the preset.

### Sensor Selection

| Argument | Default | Values |
|----------|---------|--------|
| `sensor_suite` | the car's preset | see [Sensor Suites](../guides/sensor-integration/using-sensors.md#sensor-suites) |
| `lidar_model` | `""` (suite) | `robin-w`, `vlp16`, `vlp32c`, `cube1` |
| `camera_model` | `""` (suite) | `zedxm`, `usb`, `none` |
| `imu_source` | `""` (suite) | `zed`; see [IMU Sensors](../guides/sensor-integration/imu.md) |
| `gnss_receiver` | `""` (suite) | `ublox`, `septentrio`, `garmin` |
| `use_gnss` | the car's preset (`false` on all three cars) | `true`, `false` |
| `use_ntrip` | `true` | NTRIP client for RTK corrections; runs only with GNSS on and `ublox` |
| `enable_zed_object_detection` | `""` (suite) | `true`, `false` |

### Localization Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `pose_source` | `cuda_ndt` | `cuda_ndt`, `ndt` or `mcl`; see [Localization Methods](../guides/localization-methods.md) |
| `pose_source_package` | `auto` | Derived from `pose_source`. Set it only to plug in a third-party estimator |
| `ndt_param_file` | `config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml` | Parameters of `pose_source:=ndt` |
| `cuda_ndt_param_file` | `""` (the matcher's `cuda_scan_matcher.param.yaml`) | Parameters of `pose_source:=cuda_ndt`; an Autoware-format NDT file works |
| `localization_preset` | `default` | `default`, `eagleye` or `indoor`; see [Presets](../guides/presets.md#localization-presets) |
| `use_mapless_mode` | `false` | Operation without a map or localization |
| `map_path` | [`./data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) | Map directory |
| `occupancy_grid_file` | `occupancy_grid.yaml` | Grid file name in `map_path` (`mcl` only) |
| `mcl_random_seed` | `-1` | Particle filter seed; `-1` is nondeterministic (`mcl` only) |
| `input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | Cloud feeding `ndt` and `cuda_ndt` |
| `adapi_initialize_by_board` | `false` | RViz's *Initialize with GNSS* button runs the board pose initializer, which you launch separately |

### Perception Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `perception_preset` | `lidar_only` | `lidar_only`, `camera_lidar_fusion` or `minimal`; see [Presets](../guides/presets.md#perception-presets) for the arguments it sets |
| `launch_perception` | `true` | `false` loads no model and publishes empty object lists |
| `perception_input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | Cloud feeding ground and obstacle segmentation |
| `data_path` | `$AUTOSDV_DATA_PATH`, else `./data/autoware_data` | Autoware model directory. Must be writable, or TensorRT cannot cache its engines |

### Planning and Control Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `use_speed_limit` | `true` | Cap the speed at `speed_limit_config`'s value |
| `speed_limit_config` | `autosdv_speed_limit`'s `config/speed_limit.yaml` | YAML with `max_speed_kmh`: 3 km/h as shipped, at most 10. Re-read within a second of saving |

`use_speed_limit:=false` leaves only the map's own lanelet limits.

No argument selects the planning and control values. The planning files come from
`autosdv_vehicle_description/config/planning/`, the rest from `autosdv_launch/config/`; see
[Launch Files and Configuration](../concepts/launch-files.md#component-launch-files).

### Point Cloud Backends

| Argument | Default | Meaning |
|----------|---------|---------|
| `pointcloud_backend` | `cpu` | `cpu` or `cuda`: sensing preprocessing |
| `localization_pointcloud_backend` | `cpu` | `cpu` or `cuda`: the NDT input chain |

See [CUDA Point Cloud Pipeline](../guides/cuda-pipeline.md).

### Module Toggles

Each defaults to `true`; `false` turns the module off.

| Argument | Module |
|----------|--------|
| `launch_vehicle` | the vehicle interface and the robot description (`/tf_static`) |
| `launch_system` | system monitoring and MRM |
| `launch_map` | map loading |
| `launch_sensing` | sensing |
| `launch_sensing_driver` | the sensor drivers alone, keeping the rest of sensing |
| `launch_localization` | localization |
| `launch_perception` | perception |
| `launch_planning` | planning |
| `launch_control` | control |
| `launch_api` | the Autoware AD API adapters |
| `launch_shared_pointcloud_container` | the shared `pointcloud_container` |
| `launch_empty_objects_publisher` | the empty object lists published when perception is off |
| `launch_system_monitor` | the AutoSDV system monitor (up to 25 % of a core on Jetson) |

### Other Arguments

| Argument | Default | Meaning |
|----------|---------|---------|
| `is_simulation` | `false` | Disables PWM output to the hardware |
| `use_sim_time` | `false` | Use the simulated clock |
| `rviz` | `true` | Start RViz |
| `rviz_config` | AutoSDV's `rviz/autosdv.rviz` | RViz layout to load |
| `diagnostic_graph_aggregator_graph_path` | `""` (from `pose_source`) | Diagnostic graph that gates autonomous mode |
| `component_state_monitor_topic_path` | `""` (from `pose_source`) | Topic list of the component state monitor |

## Example Launches

| Purpose | Arguments, after `vehicle_id:=car_b` |
|---------|--------------------------------------|
| Outdoors with GNSS and RTK | `use_gnss:=true` |
| Indoors on a map made with GLIM | `map_path:=<map_dir> localization_preset:=indoor pose_source:=ndt use_ntrip:=false` |
| No map and no localization | `use_mapless_mode:=true` |
| CUDA point cloud pipeline end to end | `pointcloud_backend:=cuda localization_pointcloud_backend:=cuda` |
| Camera-LiDAR fusion with traffic lights | `perception_preset:=camera_lidar_fusion` |
| Localization only | `launch_perception:=false launch_planning:=false launch_control:=false` |

## Shutdown

Press Ctrl-C in the launch terminal. `ros2 node list` should then print nothing. If nodes
remain, see [the fallback ladder](../tutorial/06-play-launch.md#fallback-ladder) for
stopping a process group. Logs are in `play_log/latest/`.

## Related

- [Command Reference](../reference/commands.md): every `just` recipe
- [Using Sensors](../guides/sensor-integration/using-sensors.md): suites, topics and frames
- [Engage and Drive Debugging](../guides/customizing/debugging.md): when the car does not
  engage or move
