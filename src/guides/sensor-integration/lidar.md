# LiDAR Sensors

Network, frame, driver and parameters of each LiDAR model. Which part of the stack each
model can feed is in the
[Sensor Capability Matrix](../../reference/hardware/sensor-capability-matrix.md).

One LiDAR runs at a time. The car's sensor suite selects it, and `lidar_model` overrides
the suite: `robin-w`, `vlp16`, `vlp32c` or `cube1`.

Files named here are in
[`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch) unless a path says
otherwise.

## Robin-W

| | |
|---|---|
| LiDAR address | `172.168.1.10` (`robin_w_device_ip` in `launch/lidar.launch.xml`), UDP port 8010 |
| Computer address | `172.168.1.100/24`, on `eno1` on the Jetson |
| Raw topic, frame | `/sensing/lidar/iv_points`, `robin_w` |
| Settings | `launch/seyond_robin_w.launch.xml` |

### Coordinate Transformation

The Robin-W's own axes are x up, y right, z forward. Its calibration entry must carry the
rotation to ROS axes (x forward, y left, z up):

```yaml
sensor_kit_base_link:
  robin_w:
    roll: 3.14159
    pitch: -1.5708
    yaw: 0.0
```

[Integration Walkthrough](./integration-walkthrough.md) explains the rotation.

### Robin-W Driver

The driver is the package `seyond`, in the submodule
[`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed). It publishes `PointXYZIRCAEDT`, which
carries the per-point time that deskewing needs. The layout is the CMake option
`POINT_TYPE`: a driver built with `PointXYZIRC` cannot be deskewed, and with
`pointcloud_backend:=cuda` the preprocessor rejects its cloud at run time.

### Clock Synchronization

The Robin-W stamps points with its own clock. The Jetson serves the time over PTP on
`eno1`:

```bash
./setup.sh --run --only robin-w-ptp --yes
systemctl is-active ptp4l phc2sys          # both: active
```

After power-on the LiDAR needs about 2.5 minutes to synchronize. The LiDAR's own PTP
settings, and what to do when it never synchronizes, are in [`docs/guides/robin_w_ptp.md`]([[ autosdv_src ]]/docs/guides/robin_w_ptp.md)
in the AutoSDV repository.

### Vertical Field of View

The horizontal field of view is 120°: the driver discards points outside ±60°. The
vertical one is **unverified**: 25° and 70° have both been published, and the driver sets
no limit. A recording settles it, because the driver publishes each point's elevation:

```bash
python3 scripts/sensor/inspect_rings.py <bag> --topic /sensing/lidar/iv_points
```

## Velodyne VLP-16

| | |
|---|---|
| LiDAR address | `192.168.10.11` (`sensor_ip`), UDP port 2368 |
| Computer address | any on that subnet (`host_ip: 0.0.0.0`) |
| Raw topic, frame | `/sensing/lidar/velodyne_points`, `vlp16` |
| Settings | `config/VLP16.param.yaml`: 600 rpm, `return_mode: SingleStrongest`, `min_range` 0.3 m |

The driver does not configure the sensor (`setup_sensor: false`), so the sensor itself must
be set to send to the computer.

`calibration_file` is `VLP16_hires.yaml`, because car A's unit is the **Hi-Res** model,
whose 16 lasers span ±10°. A standard VLP-16 spans ±15° and needs `VLP16.yaml`; with the
wrong file every point's elevation is off by a third or more.

## Velodyne VLP-32C

| | |
|---|---|
| LiDAR address | `192.168.7.10` (`sensor_ip`), UDP port 2368 |
| Computer address | `192.168.7.1/24` (`host_ip`) |
| Raw topic, frame | `/sensing/lidar/velodyne_points`, `vlp32c` |
| Settings | `config/VLP32.param.yaml`: 600 rpm, `return_mode: Dual`, `min_range` 0.3 m |

If your unit is at another address, change the sensor's address or `sensor_ip`.

The calibration entry shipped for `vlp32c` has a yaw of -0.2210 rad (-12.66°), derived from
a replay rather than measured; [`docs/reports/cuda-ndt-coss-replay.md`]([[ autosdv_src ]]/docs/reports/cuda-ndt-coss-replay.md) in the AutoSDV
repository has the working. Its position is not measured.

### Velodyne Driver

Both Velodyne models use Nebula (`nebula_ros`), which is part of Autoware: there is nothing
to install or build. It publishes `PointXYZIRCAEDT`.

## Blickfeld Cube1

| | |
|---|---|
| LiDAR address | `192.168.26.26` (`host`) |
| Computer address | `192.168.26.1/24` |
| Raw topic, frame | `/sensing/lidar/bf_lidar/points_raw`, `cube1` |
| Settings | `config/cube1.param.yaml` |
| Driver | `blickfeld_driver`, in [`src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5/`]([[ autosdv_src ]]/src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5) |
| Library | `./setup.sh --run --only blickfeld`; selecting the step accepts the library's licence |

!!! note

    None of the current cars carries a Cube1, so its launch file is not tested on hardware.

## Host Network

Give the computer its address on the LiDAR's interface, then check the link:

```bash
sudo ip addr add 172.168.1.100/24 dev eno1     # the address for your LiDAR
sudo ip link set eno1 up
ping 172.168.1.10
```

The setting is lost at reboot.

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
`/sensing/lidar/concatenated/pointcloud` in `base_link`. With `pointcloud_backend:=cpu` it
only transforms the cloud. With `cuda` it also crops the car out, deskews and filters
outliers; see [CUDA Point Cloud Pipeline](../cuda-pipeline.md).

**One LiDAR only.** The chain takes one raw topic and ends in a passthrough node, not in
Autoware's concatenator, which refuses a single input. `sensor_kit_calibration.yaml` can
hold the pose of a second LiDAR, but its cloud is not merged.

## 2-D Scan Output

`publish_scan:=true` extracts a `LaserScan` for `pose_source:=mcl` from one ring of the
cloud:

| Argument | Default | Meaning |
|---|---|---|
| `publish_scan` | `false` | publish the scan |
| `scan_ring` | none | the ring to extract. Measure it with [`scripts/sensor/inspect_rings.py`]([[ autosdv_src ]]/scripts/sensor/inspect_rings.py) |
| `scan_input_topic` | `/sensing/lidar/top/pointcloud_raw_ex` | set it to your LiDAR's raw topic |
| `scan_topic` | `/scan_raw` | the output |

It is meaningful only on the Velodyne models, where a ring is a constant elevation. The
Robin-W's `channel` field is a position in the scan pattern, not an elevation, and nothing
stops you from enabling it there. See
[Localization Methods](../localization-methods.md#scan-production-from-a-3-d-lidar).

## Restricted Field of View

NDT matches each scan to a point cloud map, and a scan constrains the pose only where it
contains structure. The Robin-W and the Cube1 see only a forward cone. In a corridor or
beside buildings that is enough; across open ground the estimate leans on the IMU and
wheel speed, most visibly in turns. Building a map is harder too, because closing a loop
needs overlapping views. See [NDT Tuning](../ndt-tuning.md) and
[Localization Diagnostics](../localization-diagnostics.md).
