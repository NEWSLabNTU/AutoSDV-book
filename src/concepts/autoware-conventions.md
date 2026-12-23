# Autoware Pipeline and Topic Names

Autoware is a pipeline of components, and **its topic names follow that pipeline**,
so `ros2 topic list` reads as a map of the system. Have one running while you read;
the planning simulation is enough:

```bash
just coss planning-sim     # then, in a second terminal with the environment sourced:
ros2 topic list | sort     # the pipeline below, as names
```

## Components

![The Autoware pipeline as AutoSDV runs it](../figures/diagrams/pipeline.webp)

| Component | Consumes | Produces | In AutoSDV |
|---|---|---|---|
| **Sensing** | raw sensor data | cleaned, deskewed point clouds; IMU; GNSS | drivers plus the preprocessing chain |
| **Localization** | point cloud, IMU, wheel odometry, map | the vehicle's pose | NDT, MCL, or visual; see [Localization Methods](../guides/localization-methods.md) |
| **Perception** | point cloud, pose, map, optionally camera | detected and tracked objects | CenterPoint, optionally camera fusion |
| **Planning** | pose, objects, map | a trajectory | Autoware's planning stack |
| **Control** | trajectory, pose, velocity | steering and acceleration commands | MPC lateral, PID longitudinal |
| **Vehicle interface** | control commands | actuator output; vehicle status back | PCA9685 PWM, hall-effect velocity |

**The map feeds three components**: localization matches against it, perception
filters with it, planning routes on it; hence the several artefacts in one map
directory ([Maps](../guides/maps.md)). **The vehicle interface closes the loop**:
localization and control consume the status it reports, so wrong velocity reporting
shows up in localization.

## Topic Namespaces

The first segment of a topic name is the component that owns it:

```
/sensing/lidar/concatenated/pointcloud
/localization/pose_estimator/pose_with_covariance
/perception/object_recognition/detection/objects
/planning/scenario_planning/trajectory
/control/command/control_cmd
/vehicle/status/velocity_status
```

So a topic name tells you which component to look at, and
`ros2 topic list | grep ^/localization` shows localization's entire interface.

### Common Namespaces

Besides the component prefixes (`/sensing/` splits into `lidar/`, `imu/`, `gnss/`,
`camera/`; `/vehicle/status/` is what the vehicle reports), `/map/` holds the loaded
map, `/system/` monitoring, diagnostics and emergency handling, and `/api/` the
external interface (operation mode, routing, engage). Outside Autoware's tree are the
ROS 2 standards:

| Topic | Meaning |
|---|---|
| `/tf`, `/tf_static` | coordinate frame transforms |
| `/clock` | simulated time, when `use_sim_time` is true |
| `/diagnostics` | node health |

### Full Topic Names

| Segment | Example | Meaning |
|---|---|---|
| component | `localization` | which Autoware component publishes it |
| role | `pose_estimator` | the job inside that component |
| what it carries | `pose_with_covariance` | the data |

The middle segment names the *role*, not the implementation: `pose_estimator` is
whichever estimator `pose_source` selected, so NDT, CUDA NDT and MCL publish to the
same topic, and switching methods changes nothing downstream.

## Frames

| Frame | Meaning |
|---|---|
| `map` | the fixed world frame the map is in |
| `odom` | a continuous, drift-prone frame; smooth but not globally correct |
| `base_link` | the vehicle body, at the centre of the rear axle |
| sensor frames | e.g. `velodyne`, `zed_camera_link`, positioned relative to `base_link` |

The chain is `map → odom → base_link → sensor`: localization provides `map → odom`,
wheel and IMU odometry `odom → base_link`, and the sensor kit's calibration the
static rest. A sensor's mounting offset lives in TF; a component that assumes the
sensor *is* the vehicle is off by that offset, which the MCL scan normalizer exists
to prevent.

## Message Types

`autoware_*` types are Autoware's own; the rest are standard ROS types:

| Type | Used for |
|---|---|
| `sensor_msgs/PointCloud2` | LiDAR |
| `sensor_msgs/Imu`, `sensor_msgs/NavSatFix` | IMU, GNSS |
| `geometry_msgs/PoseWithCovarianceStamped` | estimated pose |
| `autoware_perception_msgs/PredictedObjects` | tracked objects |
| `autoware_planning_msgs/Trajectory` | the planned path |
| `autoware_control_msgs/Control` | steering and acceleration |

!!! warning "`autoware_auto_*` is the old naming"

    Autoware 1.5.0 does not define the older `autoware_auto_msgs` types, so a
    rosbag recorded with them replays without error and satisfies no subscriber.
    That is why the Leo Drive dataset needs migrating; see
    [Datasets](../running/datasets.md).

## Debugging by Namespace

Work along the pipeline to the first component whose output is missing or wrong:

```bash
ros2 topic hz /sensing/lidar/concatenated/pointcloud            # is sensing alive?
ros2 topic hz /localization/pose_estimator/pose_with_covariance # is a pose coming out?
ros2 topic echo /planning/scenario_planning/trajectory --once   # is there a plan?
ros2 topic echo /control/command/control_cmd --once             # is a command issued?
```

The first silent one is the fault; everything downstream is a symptom. "The vehicle
will not move" is a control question only if planning produces a trajectory.

## Next

- [Runtime Inspection](./inspecting.md)
- [Localization Methods](../guides/localization-methods.md): what fills the
  `pose_estimator` role
- [Glossary](./glossary.md)
