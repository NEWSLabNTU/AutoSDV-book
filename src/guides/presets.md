# Presets

A preset is a launch file that sets the defaults of several arguments at once. Select one
by name; an argument on the command line still overrides it.

```bash
# the fusion preset, but without traffic lights
just launch "vehicle_id:=car_b perception_preset:=camera_lidar_fusion use_traffic_light_recognition:=false"
```

| Preset argument | Default | Files |
|---|---|---|
| `perception_preset` | `lidar_only` | `config/perception/preset/<name>_preset.yaml` |
| `localization_preset` | `default` | `config/localization/preset/<name>_preset.yaml` |
| `vehicle_id` | *(required)* | the car's `autosdv.preset.yaml`; see [Per-Car Defaults](sensor-integration/using-sensors.md#per-car-defaults) |

`config/` is in [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch).

## Perception Presets

| Argument | `lidar_only` *(default)* | `camera_lidar_fusion` | `minimal` |
|---|---|---|---|
| `perception_mode` | `lidar` | `camera_lidar_fusion` | `lidar` |
| `use_traffic_light_recognition` | `false` | `true` | `false` |
| `use_detection_by_tracker` | `false` | `true` | `false` |
| `use_image_segmentation_based_filter` | `false` | `true` | `false` |
| `use_pointcloud_map` | `true` | `true` | `false` |
| `use_multi_channel_tracker_merger` | `false` | not set | not set |

- **`lidar_only`** sends clustered LiDAR points to the tracker as `UNKNOWN` objects. That
  is what `use_multi_channel_tracker_merger: false` does, and only this preset sets it.
- **`camera_lidar_fusion`** needs a working camera.
- **`minimal`** is for development and debugging.
- `use_pointcloud_map` is forced to `false` with `pose_source:=mcl` and in mapless mode.

To turn perception off entirely, use `launch_perception:=false`, not a preset.

## Localization Presets

| Preset | `twist_source` | Needs |
|--------|----------------|-------|
| `default` | `gyro_odom` | the IMU and the wheel speed |
| `eagleye` | `eagleye` | GNSS with a usable fix, so also `use_gnss:=true` on the cars |
| `indoor` | `gyro_odom` | a map of a room or corridor; pass `pose_source:=ndt` |

These select the **twist** (velocity) estimator. `indoor` also loads NDT and input filter
settings for small sites, from `config/localization/indoor/`. The pose estimator is `pose_source`; see
[Localization Methods](localization-methods.md).

## Custom Presets

1. Copy a preset in the same directory, for example to `custom_preset.yaml`. The
   `_preset.yaml` suffix is part of the lookup.
2. Change the defaults in the copy.
3. Run `just build` once, which installs the new file. Later edits need no build.
4. Select it with `perception_preset:=custom`.

To check what a preset resolves to, use `play_launch resolve`, as in
[Argument Syntax](../running/on-the-vehicle.md#argument-syntax).
