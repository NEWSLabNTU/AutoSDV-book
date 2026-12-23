# LiDAR Sensors

Network, frame, driver and parameters of each LiDAR model; which stack parts each can feed
is in the [Sensor Capability Matrix](../../reference/hardware/sensor-capability-matrix.md).
One LiDAR runs at a time, selected by the sensor suite or `lidar_model` (`robin-w`,
`vlp16`, `vlp32c`, `cube1`). Files are in
[`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch) unless a path says
otherwise.

## Robin-W

| | |
|---|---|
| LiDAR address | `172.168.1.10` (`robin_w_device_ip` in `launch/lidar.launch.xml`), UDP port 8010 |
| Computer address | `172.168.1.100/24`, on `eno1` on the Jetson |
| Raw topic, frame | `/sensing/lidar/iv_points`, `robin_w` |
| Horizontal field of view | 120°: the driver discards points outside ±60° |
| Settings | `launch/seyond_robin_w.launch.xml` |

### Coordinate Transformation

The Robin-W's axes are x up, y right, z forward; its calibration entry must rotate them to
ROS axes (x forward, y left, z up):

```yaml
sensor_kit_base_link:
  robin_w:
    roll: 3.14159
    pitch: -1.5708
    yaw: 0.0
```

### Robin-W Driver

The package `seyond`, in the submodule
[`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed), publishes `PointXYZIRCAEDT`, with
the per-point time deskewing needs. The CMake option `POINT_TYPE` sets the layout: a
`PointXYZIRC` build cannot be deskewed, and `pointcloud_backend:=cuda` rejects its cloud at
run time.

### Clock Synchronization

The Robin-W stamps points with its own clock; the Jetson serves PTP time on `eno1`:

```bash
./setup.sh --run --only robin-w-ptp --yes
systemctl is-active ptp4l phc2sys          # both: active
```

The LiDAR synchronizes about 2.5 minutes after power-on. Its own PTP settings, and what to
do when it never synchronizes: [`docs/guides/robin_w_ptp.md`]([[ autosdv_src ]]/docs/guides/robin_w_ptp.md).

## Velodyne VLP-16

| | |
|---|---|
| LiDAR address | `192.168.10.11` (`sensor_ip`), UDP port 2368 |
| Computer address | any on that subnet (`host_ip: 0.0.0.0`) |
| Raw topic, frame | `/sensing/lidar/velodyne_points`, `vlp16` |
| Settings | `config/VLP16.param.yaml`: 600 rpm, `return_mode: SingleStrongest`, `min_range` 0.3 m |

The driver does not configure the sensor (`setup_sensor: false`): set the sensor itself to
send to the computer.

`calibration_file` is `VLP16_hires.yaml`: car A's unit is the **Hi-Res** model, 16 lasers
over ±10°. A standard VLP-16 spans ±15° and needs `VLP16.yaml`; the wrong file puts every
elevation off by a third or more.

## Velodyne VLP-32C

| | |
|---|---|
| LiDAR address | `192.168.7.10` (`sensor_ip`), UDP port 2368 |
| Computer address | `192.168.7.1/24` (`host_ip`) |
| Raw topic, frame | `/sensing/lidar/velodyne_points`, `vlp32c` |
| Settings | `config/VLP32.param.yaml`: 600 rpm, `return_mode: Dual`, `min_range` 0.3 m |

For a unit at another address, change the sensor's address or `sensor_ip`.

The shipped `vlp32c` calibration (yaw -0.2210 rad) was derived from a replay, not measured;
measure your own unit's.

### Velodyne Driver

Both models use Nebula (`nebula_ros`), part of Autoware, so nothing to install or build. It
publishes `PointXYZIRCAEDT`.

## Blickfeld Cube1

| | |
|---|---|
| LiDAR address | `192.168.26.26` (`host`) |
| Computer address | `192.168.26.1/24` |
| Raw topic, frame | `/sensing/lidar/bf_lidar/points_raw`, `cube1` |
| Settings | `config/cube1.param.yaml` |
| Driver | `blickfeld_driver`, in [`src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5/`]([[ autosdv_src ]]/src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5) |
| Library | `./setup.sh --run --only blickfeld`; selecting the step accepts the library's licence |

## Host Network

Give the computer its address on the LiDAR's interface and check the link:

```bash
sudo ip addr add 172.168.1.100/24 dev eno1     # the address for your LiDAR
sudo ip link set eno1 up
ping 172.168.1.10
```

It is lost at reboot.

## Driver-Only Launch

```bash
source install/setup.bash

# Robin-W, publishes /iv_points
ros2 launch autosdv_sensor_kit_launch seyond_robin_w.launch.xml

# Velodyne, publishes /velodyne_points (VLP32 and VLP32.param.yaml for a VLP-32C)
ros2 launch nebula_ros velodyne_launch_all_hw.xml sensor_model:=VLP16 \
  config_file:=$(ros2 pkg prefix --share autosdv_sensor_kit_launch)/config/VLP16.param.yaml
```

Without the kit's namespace, the topics lack the `/sensing/lidar` prefix.

## Preprocessing Chain

`launch/pointcloud_preprocessor.launch.py` turns the raw topic into
`/sensing/lidar/concatenated/pointcloud` in `base_link`. Two arguments move preprocessing to
the GPU:

| Argument | Default | Stage |
|---|---|---|
| `pointcloud_backend` | `cpu` | sensing: `cpu` only transforms the cloud; `cuda` also crops the car out, deskews and filters ring outliers |
| `localization_pointcloud_backend` | `cpu` | the NDT input chain: crop box, voxel grid, random downsample |

```bash
just launch "vehicle_id:=car_b pointcloud_backend:=cuda localization_pointcloud_backend:=cuda"
```

- Deskewing needs a per-point time, so `pointcloud_backend:=cuda` works with `robin-w` (see
  [Robin-W Driver](#robin-w-driver)), `vlp16` and `vlp32c`; with `cube1` the launch stops
  with an error.
- Every CUDA stage must load into one container, `pointcloud_container`: the stages pass
  GPU memory by an id that is valid only inside one process. Hence each argument covers a
  whole stage.
- `localization_pointcloud_backend:=cuda` gives the same pose quality as the CPU chain.
- Autoware 1.5.0 lacks a standalone CUDA crop box and random downsample; AutoSDV adds them
  in [`src/sensing/cuda_pointcloud_filters`](https://github.com/NEWSLabNTU/cuda_pointcloud_filters/tree/6a5687be711121e040096714861809b2511ec9a7),
  submitted upstream as
  [autoware_universe#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301).
  Data flow: [`docs/design/cuda-pipeline-data-flow.md`]([[ autosdv_src ]]/docs/design/cuda-pipeline-data-flow.md).

**One LiDAR only.** The chain takes one raw topic and ends in a passthrough node, since
Autoware's concatenator refuses a single input. `sensor_kit_calibration.yaml` can hold a
second LiDAR's pose, but its cloud is not merged.

## 2-D Scan Output

`publish_scan:=true` extracts a `LaserScan` for `pose_source:=mcl` from one ring:

| Argument | Default | Meaning |
|---|---|---|
| `publish_scan` | `false` | publish the scan |
| `scan_ring` | none | the ring to extract; measure it with [`scripts/sensor/inspect_rings.py`]([[ autosdv_src ]]/scripts/sensor/inspect_rings.py) |
| `scan_input_topic` | `/sensing/lidar/top/pointcloud_raw_ex` | set it to your LiDAR's raw topic |
| `scan_topic` | `/scan_raw` | the output |

It is meaningful only on the Velodyne models, where a ring has constant elevation. The
Robin-W's `channel` is a scan-pattern position, not an elevation, yet nothing stops you
enabling it there. See
[Localization Methods](../localization-methods.md#scan-production-from-a-3-d-lidar).

## Restricted Field of View

The Robin-W and Cube1 see only a forward cone. NDT works in a corridor or beside
buildings; across open ground the pose leans on the IMU and wheel speed, most visibly in
turns, and closing a mapping loop is harder.
