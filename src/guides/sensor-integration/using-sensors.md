# Using Sensors

The sensor suites, what each car selects, and what the sensors publish. To start the
sensors on a car and check them one by one, follow
[Sensor Bring-up](../../tutorial/08-bring-up-sensors.md).

## Per-Car Defaults

`vehicle_id` selects
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>/`, whose
`autosdv.preset.yaml` sets the suite:

| `vehicle_id` | `sensor_suite` | `use_gnss` |
|---|---|---|
| `car_a` | `vlp16_zed` | `false` |
| `car_b` | `robin_zed` | `false` |
| `car_c` | `robin_zed` | `false` |

The same folder holds the car's calibration in `autosdv_sensor_kit/`:

| File | Content |
|---|---|
| `sensors_calibration.yaml` | `base_link` to `sensor_kit_base_link` |
| `sensor_kit_calibration.yaml` | `sensor_kit_base_link` to each sensor frame |
| `imu_corrector.param.yaml` | gyro bias and standard deviation |

Each file's header comment says whether its values were measured on that car.

## Sensor Suites

`sensor_suite` sets every sensor at once
(`autosdv_sensor_kit_launch/launch/sensing.launch.xml`):

| `sensor_suite` | `lidar_model` | `camera_model` | `imu_source` | `gnss_receiver` | `use_gnss` | ZED object detection |
|---|---|---|---|---|---|---|
| `robin_zed` | `robin-w` | `zedxm` | `zed` | `ublox` | `true` | on |
| `vlp16_zed` | `vlp16` | `zedxm` | `zed` | `ublox` | `false` | off |
| `vlp32c_zed` | `vlp32c` | `zedxm` | `zed` | `ublox` | `true` | on |
| `vlp32c_zed_imu` | `vlp32c` | `none` | `zed` | `ublox` | `true` | off |
| `cube1_usb` | `cube1` | `usb` | `mpu9250` | `ublox` | `true` | off |
| `custom` | `vlp32c` | `zedxm` | `mpu9250` | `garmin` | `true` | off |

A car's preset overrides the suite's `use_gnss`, so GNSS is off on all three cars unless
you pass `use_gnss:=true`. `mpu9250` is an external IMU that the current cars do not
carry: with `cube1_usb` or `custom`, pass `imu_source:=zed`. The `robin_zed_mpu` and
`vlp32c_zed_mpu` suites differ from `robin_zed` and `vlp32c_zed` only in that IMU.

## Sensor Overrides

An individual argument overrides the suite:

```bash
just launch "vehicle_id:=car_b use_gnss:=true"
just launch "vehicle_id:=car_b camera_model:=none"
just launch "vehicle_id:=car_a enable_zed_object_detection:=true"
```

The arguments and their values are in
[Sensor Selection](../../running/on-the-vehicle.md#sensor-selection).

## Topics

| Sensor | Topic | `header.frame_id` | Rate |
|---|---|---|---|
| Robin-W, raw | `/sensing/lidar/iv_points` | `robin_w` | 10 Hz |
| VLP-16, raw | `/sensing/lidar/velodyne_points` | `vlp16` | 10 Hz |
| VLP-32C, raw | `/sensing/lidar/velodyne_points` | `vlp32c` | 10 Hz |
| Cube1, raw | `/sensing/lidar/bf_lidar/points_raw` | `cube1` | |
| any LiDAR, preprocessed | `/sensing/lidar/concatenated/pointcloud` | `base_link` | the raw rate |
| ZED image | `/sensing/camera/zedxm/rgb/color/rect/image` | | 15 Hz with object detection, else 30 Hz |
| ZED IMU, raw | `/sensing/camera/zedxm/imu/data` | | about 100 Hz |
| IMU, corrected | `/sensing/imu/imu_data` | | the raw rate |
| u-blox fix | `/sensing/gnss/ublox/nav_sat_fix` | `gnss_base_link` | 10 Hz configured |
| GNSS pose in the map frame | `/sensing/gnss/pose_with_covariance` | | |
| wheel speed | `/vehicle/status/velocity_status` | `base_link` | 20 Hz |

The ZED publishes an image only while something subscribes to it.

## Related

- Per sensor: [LiDAR](./lidar.md), [Camera](./camera.md), [IMU](./imu.md),
  [GNSS](./gnss.md)
- [Sensor Capability Matrix](../../reference/hardware/sensor-capability-matrix.md): the
  LiDAR models side by side
- [Sensor Troubleshooting](./troubleshooting.md)
- [Adding a Sensor](./adding-sensor.md)
