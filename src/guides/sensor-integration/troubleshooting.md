# Sensor Troubleshooting

Symptoms, causes and fixes, by sensor. The checks of topic, rate, frame and transform are
in [Sensor Bring-up](../../tutorial/08-bring-up-sensors.md), and the inspection commands in
[Runtime Inspection](../../concepts/inspecting.md).

A node's log is in `play_log/latest/node/<node_name>/` (`out` and `err`), and in the web UI
on port 8081.

## Any Sensor

| Symptom | Cause | Fix |
|---|---|---|
| no topic of the sensor | the suite does not include it, or the driver failed | check `sensor_suite` in the car's preset, then the driver's log |
| the data appears in the wrong place or rotated | wrong entry in the calibration | edit the car's `sensor_kit_calibration.yaml` (metres and radians) and relaunch; no rebuild |
| an edit to a calibration file changes nothing | it is another car's file | edit the folder of the `vehicle_id` you launch |
| dropped messages, gaps in clouds | small kernel socket buffers | `./setup.sh --rerun cyclonedds-sysctl` |
| high CPU load | object detection, or perception | `enable_zed_object_detection:=false`, `launch_perception:=false` or `launch_system_monitor:=false` |
| permission denied on a serial device or camera | your user is not in the group | `sudo usermod -aG dialout,video $USER`, then log out and in |

On a Jetson, use `tegrastats` or [`scripts/profiling/jetson_gpu_sampler.py`]([[ autosdv_src ]]/scripts/profiling/jetson_gpu_sampler.py) for the GPU load;
`nvidia-smi` does not report it.

## LiDAR

| Symptom | Cause | Fix |
|---|---|---|
| no raw cloud | no network link | `ping` the LiDAR and set the computer's address; both are in [LiDAR Sensors](./lidar.md) |
| `ping` works, no raw cloud | a firewall, or a Velodyne that sends to another address | `sudo ufw allow from <lidar_ip>`; set the destination on the sensor |
| raw cloud, but `concatenated/pointcloud` is silent | no transform to `base_link` | keep `launch_vehicle` on; check `tf2_echo base_link <frame>` |
| Robin-W cloud stands upright or is upside down | its rotation is missing | `roll: 3.14159`, `pitch: -1.5708`; see [Coordinate Transformation](./lidar.md#coordinate-transformation) |
| Robin-W stamps are years or 37 s off | clock not synchronized | wait 2.5 minutes after power-on, then check both services in [Clock Synchronization](./lidar.md#clock-synchronization) |
| the launch stops with a `ValueError` naming a per-point time offset | `pointcloud_backend:=cuda` with `cube1` | use `pointcloud_backend:=cpu` |
| the CUDA preprocessor rejects the Robin-W cloud | the driver was built with `PointXYZIRC` | rebuild `seyond` with the default `POINT_TYPE` |

The first launch with perception compiles TensorRT models for 10-30 minutes. That repeats
on every launch if the model directory is not writable; see
[TensorRT Engines](../../reference/commands.md#tensorrt-engines).

## Camera

| Symptom | Cause | Fix |
|---|---|---|
| `ZED_Explorer` finds no camera | GMSL cable, capture card or its driver | check the cable, power the camera off and on, reboot the Jetson |
| hangs at `=== CAMERA OPENING ===` | an empty or dead `DISPLAY`, or VirtualGL in `LD_PRELOAD` | the sensor kit clears both; in your own shell, `unset DISPLAY LD_PRELOAD` first |
| `CAMERA STREAM FAILED TO START` or `(Argus) Error Timeout` | the ZED X daemon is stuck | `sudo service zed_x_daemon restart`, wait 25 s, relaunch. Restarting `nvargus-daemon` alone is not enough |
| `zed_components` is missing, or fails to build or load | the ZED SDK is absent or not 5.4.1 | `./setup.sh --run --only zed-sdk --yes` prints the installed version |
| the image topic is silent | nothing subscribes to it | normal; `ros2 topic hz` on it starts it |
| topics are under `/zedxm/zed_node` | the wrapper's own launch file was used | see [Namespace Workaround](./camera.md#namespace-workaround) |
| RViz is black or crashes over VNC | the VNC desktop has no GPU | TurboVNC with VirtualGL: `./setup.sh --run --only turbovnc-virtualgl turbovnc-xstartup` |

The daemon's log is `journalctl -u zed_x_daemon`.

## IMU

| Symptom | Cause | Fix |
|---|---|---|
| no `/sensing/camera/zedxm/imu/data` | the ZED is not running | see [Camera](#camera) |
| the raw topic runs, `/sensing/imu/imu_data` is silent | no transform to `zedxm_imu_link` | check `tf2_echo base_link zedxm_imu_link` |
| the same, with an incompatible QoS warning | the raw topic is Best Effort | `ros2 topic info -v` on it must say `RELIABLE`; `zed_imu_qos.yaml` sets that |
| the heading drifts while the car stands still | wrong gyro bias | measure the bias and edit the car's `imu_corrector.param.yaml` |

## GNSS

| Symptom | Cause | Fix |
|---|---|---|
| no `/sensing/gnss` topics | GNSS is off in the car's preset | `use_gnss:=true` |
| `/dev/ublox-gps` is missing | the udev rule is not installed | `./setup.sh --run --only ublox-udev`, then plug it in again |
| status stays `-1` | too few satellites | open sky, check the antenna cable, wait up to 10 minutes after a cold start |
| no `/sensing/gnss/ntrip/rtcm` | no internet, or no account | set `username` and `password` in `ntrip.launch.xml` |
| corrections arrive, status stays `0` | the solution has not converged | wait up to 10 minutes; place the antenna higher, away from reflecting surfaces |
| no Garmin data | another device name, or `gpsd` holds the port | check `ls /dev/ttyUSB*`; stop `gpsd` |

## Problem Reports

Search the [AutoSDV issues](https://github.com/NEWSLabNTU/AutoSDV/issues) first. In a new
one, give the car and its sensors, the full launch command, the output of
`ros2 topic list`, and the `play_log/latest/` logs of the nodes concerned.
