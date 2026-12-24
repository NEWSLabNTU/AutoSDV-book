# On the Vehicle

The command that starts AutoSDV on a car, and its arguments. For a guided first start,
follow [Sensor Bring-up](../tutorial/08-bring-up-sensors.md) and
[Vehicle Actuation and Speed Control](../tutorial/09-drive-the-vehicle.md).

## Launch Command

```bash
just launch vehicle_id:=my_car
just launch "vehicle_id:=my_car pose_source:=ndt launch_perception:=false"
```

`vehicle_id` is required and has no default, because the cars differ in their stop PWM.
Several arguments go in **one quoted string**; the recipe refuses an `ARGS=` prefix. It
sources the environment and runs:

```bash
play_launch launch --web-addr 0.0.0.0:8081 autosdv_launch autosdv.launch.yaml [ARGS]
```

It adds `rviz:=false` when `$DISPLAY` is unset. The web UI, on port 8081, is reachable
from the network. `play_launch` takes the same arguments as `ros2 launch`; see
[play_launch](../tutorial/06-play-launch.md).

## Vehicle Instances

`vehicle_id` names a folder, `individual_params/config/<vehicle_id>/`, in the
`individual_params` package ([`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config)).
The folder holds the values measured on one physical car:

| File | Contents |
|------|----------|
| `autosdv_vehicle/actuator.param.yaml` | ESC neutral (stop) and brake PWM, servo centre and ends, steering ratio |
| `autosdv_vehicle/speed_controller.param.yaml` | the car's tuning of the speed controller; empty until tuned |
| `autosdv_sensor_kit/` | sensor calibration (`sensor_kit_calibration.yaml`) and IMU bias (`imu_corrector.param.yaml`) |
| `autosdv.preset.yaml` | defaults for `sensor_model`, `vehicle_model`, `sensor_suite` and `use_gnss` |

The repository ships example instances for its own cars, plus `sim`, the simulated
nominal car (the nominal `actuator.yaml` values, never a physical car). To add your car,
copy `sim` to a new name, edit the files, and rebuild the package:

```bash
cd src/param/autoware_individual_params/individual_params/config
cp -r sim my_car
# edit my_car/autosdv.preset.yaml, my_car/autosdv_vehicle/actuator.param.yaml, ...
cd -
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-select individual_params     # or: just build
```

The tools that take `--vehicle-id` read the same folders, so a new instance needs no other
registration; the PWM and calibration tools (`keyboard_pwm_control.py`, the steering and
motor fits) list the folders in `--help` and refuse an unknown name. Another fleet keeps its cars in its own `individual_params`
package (same package name, its own repository), not in ours.

## Argument Syntax

- `name:=value`, in any order; booleans are lowercase `true` and `false`.
- An empty default (`""`) means "use the sensor suite's value".
- A misspelled argument is accepted silently, and the default is used.

To resolve a set of arguments without starting any node:

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=my_car pose_source:=mcl -o ./tmp/resolved.yaml
```

Which file wins when several define a setting: [Setting Resolution](../guides/customizing/settings.md).

## Launch Arguments

Defaults are those of [`src/launcher/autosdv_launch/launch/autosdv.launch.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/launch/autosdv.launch.yaml).

### Vehicle Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `vehicle_id` | *(required)* | the car's folder in [`individual_params/config/`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config); see [Vehicle Instances](#vehicle-instances) |
| `vehicle_model` | `autosdv_vehicle` | Vehicle description package prefix; also selects the planning values (`autosdv_vehicle` carries the small-car ones) |
| `sensor_model` | `autosdv_sensor_kit` | Sensor kit description package prefix |

The car's `autosdv.preset.yaml` sets the defaults of `sensor_model`, `vehicle_model`,
`sensor_suite` and `use_gnss`; the command line overrides it.

### Sensor Selection

| Argument | Default | Values |
|----------|---------|--------|
| `sensor_suite` | the car's preset | see [Sensor Suites](../guides/sensor-integration/using-sensors.md#sensor-suites) |
| `lidar_model` | `""` (suite) | `robin-w`, `vlp16`, `vlp32c`, `cube1` |
| `camera_model` | `""` (suite) | `zedxm`, `usb`, `none` |
| `imu_source` | `""` (suite) | `zed`; see [IMU Sensors](../guides/sensor-integration/imu.md) |
| `gnss_receiver` | `""` (suite) | `ublox`, `septentrio`, `garmin` |
| `use_gnss` | the car's preset (`false` in every shipped instance) | `true`, `false` |
| `use_ntrip` | `true` | NTRIP client for RTK corrections; runs only with GNSS on and `ublox` |
| `enable_zed_object_detection` | `""` (suite) | `true`, `false` |

### Localization Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `pose_source` | `cuda_ndt` | `cuda_ndt`, `ndt` or `mcl`; see [Localization Methods](../guides/localization-methods.md) |
| `pose_source_package` | `auto` | Derived from `pose_source`; set only for a third-party estimator |
| `ndt_param_file` | `config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml` | Parameters of `pose_source:=ndt` |
| `cuda_ndt_param_file` | `""` (the matcher's `cuda_scan_matcher.param.yaml`) | Parameters of `pose_source:=cuda_ndt`; an Autoware-format NDT file works |
| `localization_preset` | `default` | `default`, `eagleye` or `indoor`; see [Presets](../guides/presets.md#localization-presets) |
| `use_mapless_mode` | `false` | Operation without a map or localization |
| `map_path` | [`./data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) | Map directory |
| `occupancy_grid_file` | `occupancy_grid.yaml` | Grid file name in `map_path` (`mcl` only) |
| `mcl_random_seed` | `-1` | Particle filter seed; `-1` is nondeterministic (`mcl` only) |
| `input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | Cloud feeding `ndt` and `cuda_ndt` |
| `adapi_initialize_by_board` | `false` | RViz's *Initialize with GNSS* button runs the board pose initializer (launched separately) |

### Perception Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `perception_preset` | `lidar_only` | `lidar_only`, `camera_lidar_fusion` or `minimal`; see [Presets](../guides/presets.md#perception-presets) for the arguments it sets |
| `launch_perception` | `true` | `false` loads no model and publishes empty object lists |
| `perception_input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | Cloud feeding ground and obstacle segmentation |
| `data_path` | `$AUTOSDV_DATA_PATH`, else `./data/autoware_data` | Autoware model directory; must be writable for TensorRT to cache its engines |

### Planning and Control Selection

| Argument | Default | Meaning |
|----------|---------|---------|
| `use_speed_limit` | `true` | Cap the speed at `speed_limit_config`'s value |
| `speed_limit_config` | `autosdv_speed_limit`'s `config/speed_limit.yaml` | YAML with `max_speed_kmh`: 3 km/h as shipped, at most 10; re-read within a second of saving |

`use_speed_limit:=false` leaves only the map's lanelet limits. No argument selects the
planning and control values: the planning files come from
`autosdv_vehicle_description/config/planning/`, the rest from `autosdv_launch/config/`; see
[Launch Files and Configuration](../concepts/launch-files.md#component-launch-files).

### Point Cloud Backends

`pointcloud_backend` (sensing) and `localization_pointcloud_backend` (the NDT input chain),
both `cpu` by default, take `cuda`; see [Preprocessing Chain](../guides/sensor-integration/lidar.md#preprocessing-chain).

### Module Toggles

Each defaults to `true`.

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

## Example Launches

| Purpose | Arguments, after `vehicle_id:=my_car` |
|---------|--------------------------------------|
| Outdoors with GNSS and RTK | `use_gnss:=true` |
| Indoors on a map made with GLIM | `map_path:=<map_dir> localization_preset:=indoor pose_source:=ndt use_ntrip:=false` |
| No map and no localization | `use_mapless_mode:=true` |
| CUDA point cloud pipeline end to end | `pointcloud_backend:=cuda localization_pointcloud_backend:=cuda` |
| Camera-LiDAR fusion with traffic lights | `perception_preset:=camera_lidar_fusion` |
| Localization only | `launch_perception:=false launch_planning:=false launch_control:=false` |

## Shutdown

Press Ctrl-C in the launch terminal; `ros2 node list` should then print nothing. If nodes
remain, see [the fallback ladder](../tutorial/06-play-launch.md#fallback-ladder). Logs are
in `play_log/latest/`.
If the car does not engage or move, see
[Engage and Drive Debugging](../guides/customizing/debugging.md).
