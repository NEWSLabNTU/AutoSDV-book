# Integration Walkthrough: Robin-W LiDAR

This page follows the **Seyond Robin-W LiDAR** through every file that makes it part of
AutoSDV. Every other sensor uses the same places; to add your own, continue with
[Adding a New Sensor](./adding-sensor.md).

In the paths below, `<kit>` is [`src/sensor_kit/autosdv_sensor_kit_launch`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764) and `<car>` is
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>`.

| what | where |
|---|---|
| driver | [`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed) |
| mounting position, per car | `<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml` |
| coordinate frame | `<kit>/autosdv_sensor_kit_description/urdf/sensor_kit.xacro` |
| driver start | `<kit>/autosdv_sensor_kit_launch/launch/lidar.launch.xml` |
| raw topic to Autoware | `<kit>/autosdv_sensor_kit_launch/launch/pointcloud_preprocessor.launch.py` |

## Physical Sensor

The Robin-W is a solid-state LiDAR facing forward, with a 120° horizontal field of view.
It sends its data over Ethernet from `172.168.1.10`. Network setup and settings are in
[LiDAR Sensors](./lidar.md).

## Driver Package

The driver is a Git submodule. It connects to the sensor and publishes
`sensor_msgs/PointCloud2` in the `PointXYZIRCAEDT` layout, which carries a time offset for
each point. That offset is what lets the CUDA pipeline correct for the car's motion during
a scan.

## Mounting Position

Each car has its own file. The Robin-W's entry in car B's:

```yaml
sensor_kit_base_link:
  robin_w:
    x: 0.0
    y: 0.0
    z: 0.0
    roll: 3.14159
    pitch: -1.5708
    yaw: 0.0
```

The position is still zero because it has not been measured on that car.

### Mounting Rotation

The rotation is there because the Robin-W's axes are not the ones ROS uses:

| axis | Robin-W | ROS (REP-103) |
|---|---|---|
| X | up | forward |
| Y | right | left |
| Z | forward | up |

A roll of 180° and a pitch of -90° turn one into the other. Without them the cloud stands
on end in RViz.

## Coordinate Frame

`sensor_kit.xacro` creates the frame `robin_w` from those six numbers:

```xml
<joint name="robin_w_joint" type="fixed">
  <origin
    xyz="${calibration['sensor_kit_base_link']['robin_w']['x']} ..."
    rpy="${calibration['sensor_kit_base_link']['robin_w']['roll']} ..."
  />
  <parent link="sensor_kit_base_link"/>
  <child link="robin_w"/>
</joint>
```

## Driver Start

`lidar.launch.xml` starts the driver of the selected `lidar_model`:

```xml
<push-ros-namespace namespace="lidar"/>
...
<group if="$(eval &quot;'$(var lidar_model)'=='robin-w'&quot;)">
  <include file="$(find-pkg-share autosdv_sensor_kit_launch)/launch/seyond_robin_w.launch.xml"
           if="$(var launch_driver)">
    <arg name="device_ip" value="$(var robin_w_device_ip)"/>
    <arg name="frame_id" value="robin_w"/>
  </include>
</group>
```

- `frame_id` names the frame created above. The two must match.
- The driver publishes `iv_points`. The namespace makes it `/sensing/lidar/iv_points`.
- `lidar_model` comes from the car's `sensor_suite`, for example `robin_zed`.

## Preprocessing

Autoware does not read the raw topic. `pointcloud_preprocessor.launch.py` looks it up by
model and publishes one cloud, in `base_link`, whatever the LiDAR:

```python
LIDAR_TOPICS = {
    "vlp32c": "/sensing/lidar/velodyne_points",
    "vlp16": "/sensing/lidar/velodyne_points",
    "cube1": "/sensing/lidar/bf_lidar/points_raw",
    "robin-w": "/sensing/lidar/iv_points",
}
```

The Robin-W's data therefore takes this path:

1. The sensor sends packets over Ethernet.
2. The driver publishes `/sensing/lidar/iv_points`, in the frame `robin_w`.
3. The preprocessor transforms it to `base_link` and publishes
   `/sensing/lidar/concatenated/pointcloud`.
4. Localization and perception read that topic.

## Verification

With the stack running:

```bash
ros2 topic hz /sensing/lidar/iv_points
ros2 topic hz /sensing/lidar/concatenated/pointcloud
ros2 run tf2_ros tf2_echo sensor_kit_base_link robin_w
```
