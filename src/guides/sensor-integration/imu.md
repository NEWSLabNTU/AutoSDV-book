# IMU Sensors

The cars use the IMU built into the ZED X Mini (`imu_source:=zed`): accelerometer and
gyroscope, published at 100 Hz.

## Data Flow

| Step | Node | Publishes |
|---|---|---|
| 1 | ZED driver | `/sensing/camera/zedxm/imu/data` |
| 2 | `imu_corrector` | `/sensing/imu/imu_data` |
| 3 | `gyro_odometer` | the twist the EKF fuses |

`imu_corrector` subtracts the car's gyro bias. The point cloud deskewing of
`pointcloud_backend:=cuda` reads `/sensing/imu/imu_data` too.

## Parameters

| Setting | File |
|---|---|
| publishing rate, `sensors.sensors_pub_rate: 100.` (at most 400) | `zed_wrapper/config/common_stereo.yaml` |
| gyro bias and standard deviation | the car's `autosdv_sensor_kit/imu_corrector.param.yaml` |
| Reliable QoS for the IMU topic | `autosdv_sensor_kit_launch/config/zed_imu_qos.yaml` |
| camera streams off, for `camera_model:=none` | `autosdv_sensor_kit_launch/config/zed_imu_minimal.yaml` |

The car's `imu_corrector.param.yaml` is in
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>/`. Its header
comment says whether the bias was measured on that car.

## Frame

The messages are in the frame `zedxm_imu_link`. The ZED driver publishes the transform to
it (`sensors.publish_imu_tf`), on `/tf`, or on `/tf_static` when the camera runs for its IMU
alone. It is not in `sensor_kit_calibration.yaml`. Without that transform `imu_corrector`
drops every message.

`gyro_bias_estimator` also runs, and reports a gyro bias diagnostic.

When the raw topic runs and `/sensing/imu/imu_data` does not, see
[Sensor Troubleshooting](./troubleshooting.md#imu).
