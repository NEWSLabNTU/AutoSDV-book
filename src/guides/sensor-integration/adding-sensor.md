# Adding a New Sensor

A checklist for giving AutoSDV a sensor it does not support yet. Each step shows, as an
example, how the **Seyond Robin-W** LiDAR is wired through the same file.

In the paths below, `<kit>` is [`src/sensor_kit/autosdv_sensor_kit_launch`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764) and `<car>` is
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>`.

## Integration Checklist

### 1. Driver

Add the driver as a submodule and run it alone before touching AutoSDV:

```bash
cd ~/AutoSDV
git submodule add <driver_repository_url> src/sensor_component/external/<driver>
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select <driver_package>
source install/setup.bash
ros2 launch <driver_package> <launch_file>
```

In a second terminal, check the rate and one message:

```bash
ros2 topic hz /<driver_topic>
ros2 topic echo /<driver_topic> --once
```

The Robin-W's driver is [`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed). It
publishes `sensor_msgs/PointCloud2` in the `PointXYZIRCAEDT` layout, whose per-point time
offset lets the CUDA pipeline correct for the car's motion during a scan. Its network
settings are in [LiDAR Sensors](./lidar.md).

### 2. Mounting Position

Measure the sensor's position from `sensor_kit_base_link`: `x` forward, `y` left, `z` up,
in metres. If the sensor's own axes differ, work out the rotation too. The Robin-W's do:

| axis | Robin-W | ROS (REP-103) |
|---|---|---|
| X | up | forward |
| Y | right | left |
| Z | forward | up |

A roll of 180° and a pitch of -90° turn one into the other; without them the cloud stands
on end in RViz.

### 3. Calibration Entry

Add the sensor to **every** car's calibration file and to `config/default`: the robot
description is shared, so a car without the entry fails to start.

**File**: `<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml`

```yaml
sensor_kit_base_link:
  your_sensor:
    x: 0.15
    y: 0.0
    z: 0.20
    roll: 0.0     # radians
    pitch: 0.0
    yaw: 0.0
```

Car B's Robin-W entry is `roll: 3.14159`, `pitch: -1.5708`, with the position still zero
because it has not been measured on that car.

### 4. Robot Description

**File**: `<kit>/autosdv_sensor_kit_description/urdf/sensor_kit.xacro`, which creates the
sensor's frame (`robin_w` for the Robin-W) from those six numbers:

```xml
<joint name="your_sensor_joint" type="fixed">
  <origin
    xyz="${calibration['sensor_kit_base_link']['your_sensor']['x']}
         ${calibration['sensor_kit_base_link']['your_sensor']['y']}
         ${calibration['sensor_kit_base_link']['your_sensor']['z']}"
    rpy="${calibration['sensor_kit_base_link']['your_sensor']['roll']}
         ${calibration['sensor_kit_base_link']['your_sensor']['pitch']}
         ${calibration['sensor_kit_base_link']['your_sensor']['yaw']}"
  />
  <parent link="sensor_kit_base_link"/>
  <child link="your_sensor"/>
</joint>
<link name="your_sensor"/>
```

!!! warning "Comments in this file"

    Do not write a colon followed by a space inside an XML comment here. The comment
    ends up in a launch parameter, and the stack then never starts.

### 5. Launch Entry

**File**: `<kit>/autosdv_sensor_kit_launch/launch/<type>.launch.xml`, where `<type>` is
`lidar`, `camera`, `imu` or `gnss`. It starts the driver of the selected model; for a
LiDAR that is `lidar_model`, which comes from the car's `sensor_suite` (for example
`robin_zed`):

```xml
<group if="$(eval &quot;'$(var lidar_model)'=='your_sensor'&quot;)">
  <include file="$(find-pkg-share your_driver)/launch/your_sensor.launch.xml"
           if="$(var launch_driver)">
    <arg name="frame_id" value="your_sensor"/>
  </include>
</group>
```

The driver's `frame_id` must be the link name from step 4. The file runs inside the
`/sensing/lidar` namespace, so a relative topic `points` ends up on
`/sensing/lidar/points`, and the Robin-W's `iv_points` on `/sensing/lidar/iv_points`. Put
the driver's own parameters in `<kit>/autosdv_sensor_kit_launch/config/`.

### 6. Point Cloud Preprocessor

LiDARs only. Autoware reads `/sensing/lidar/concatenated/pointcloud`, which the
preprocessor publishes in `base_link` from the raw topic it looks up by model.

**File**: `<kit>/autosdv_sensor_kit_launch/launch/pointcloud_preprocessor.launch.py`

```python
LIDAR_TOPICS = {
    "vlp32c": "/sensing/lidar/velodyne_points",
    "vlp16": "/sensing/lidar/velodyne_points",
    "cube1": "/sensing/lidar/bf_lidar/points_raw",
    "robin-w": "/sensing/lidar/iv_points",
    "your_sensor": "/sensing/lidar/points",
}
```

Add the model to `DESKEWABLE` as well only if its points carry a time offset
(`PointXYZIRCAEDT`); `pointcloud_backend:=cuda` needs that.

### 7. Sensor Suite

Optional. `lidar_model:=your_sensor` already works. To select the whole sensor set by one
name, add a suite: a block of `suite_*` values in
`<kit>/autosdv_sensor_kit_launch/launch/sensing.launch.xml`, copied from an existing one.
Then make it a car's default in `<car>/autosdv.preset.yaml`.

### 8. Integration Test

```bash
just build
just launch vehicle_id:=<car> lidar_model:=your_sensor
```

```bash
ros2 topic hz /sensing/lidar/points                      # the driver
ros2 topic hz /sensing/lidar/concatenated/pointcloud     # what Autoware reads
ros2 run tf2_ros tf2_echo sensor_kit_base_link your_sensor
```

In RViz, set the fixed frame to `base_link`: the floor must be flat and below the car, and
a person standing in front must appear in front.

## Troubleshooting

| symptom | check |
|---|---|
| the cloud is rotated or upside down | the calibration rotation, and the sensor's own axes |
| the raw topic is missing | the driver alone (step 1), then the network or USB connection |
| the raw topic works, `concatenated/pointcloud` does not | the `LIDAR_TOPICS` entry (step 6) |
| no transform to the sensor | the link name against the driver's `frame_id` |
| the stack does not start after a URDF change | a missing calibration key in this car's file, or a colon and space in a comment |

The logs are in `play_log/latest/`. Settings of the supported sensors:
[LiDAR](./lidar.md), [Camera](./camera.md), [IMU](./imu.md), [GNSS](./gnss.md).
