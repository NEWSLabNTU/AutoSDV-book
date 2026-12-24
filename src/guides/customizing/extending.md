# Extending Perception and Localization

Where your own detector, sensor, node or pose estimator plugs in, and what each must
publish. The example puts your own YOLO model into the ZED X Mini's detector and wires its
objects into Autoware's tracker.

## Perception Data Flow

With the default `perception_preset:=lidar_only`, two LiDAR detectors are merged into
`/perception/object_recognition/detection/objects`, tracked, and published on
`/perception/object_recognition/objects`. The obstacle segmentation cloud
(`/perception/obstacle_segmentation/pointcloud`) feeds the occupancy grid
(`/perception/occupancy_grid_map/map`) and emergency braking. Planning consumes only the
objects, the cloud and the grid.

![Perception data flow: LiDAR detections merged, tracked and predicted into object_recognition/objects, beside the obstacle cloud and occupancy grid, all feeding planning and AEB; your detector joins at multi_object_tracker](../../figures/diagrams/extending-plugins.webp)

The three plug-in points:

| plug-in point | what you do | consequence |
|---|---|---|
| **before** perception: a new or different sensor | add a driver and feed its cloud or image into sensing | downstream works unchanged if topic and frame match what sensing expects |
| **into** perception: a new detector | publish `autoware_perception_msgs/msg/DetectedObjects` and make the tracker consume it | the tracker's inputs are chosen by `object_recognition_tracking_multi_object_tracker_input_channels_param_path` in `components/tier4_perception_component.launch.xml` |
| **instead of** perception | `launch_perception:=false launch_empty_objects_publisher:=false`, and your node publishes `/perception/object_recognition/objects` | you must also provide the occupancy grid and the obstacle cloud, or planning and AEB block |

Check with `ros2 topic info -v <topic>` that your output has the subscriber you expect;
an unsubscribed topic is a dead end.

## Example: ZED Object Detection with a Custom Model

The ZED SDK can run an object detector and report tracked 3-D boxes with stereo depth.
With `sensor_suite:=robin_zed` it is **on by default** (`suite_enable_zed_od` in the
sensor kit's `sensing.launch.xml`), yet its output reaches nothing:

| Source | Publishes | Read by |
|---|---|---|
| ZED SDK detector, in the ZED node | `/sensing/camera/zedxm/obj_det/objects` (`zed_msgs/ObjectsStamped`) | `autoware_zed_converter` |
| `autoware_zed_converter` | `/perception/object_recognition/detection/camera_objects` (`DetectedObjects`) | **nothing**: no Autoware 1.5.0 node subscribes to it |
| LiDAR: CenterPoint + clustering | `/perception/object_recognition/detection/objects` | `multi_object_tracker`, then prediction, then `/perception/object_recognition/objects`, which planning reads |

If you do not use it, free the GPU with `enable_zed_object_detection:=false`.

### Step 1: Custom YOLO Model

The SDK runs a YOLO-like ONNX model itself (`CUSTOM_YOLOLIKE_BOX_OBJECTS`). Export an
Ultralytics model with a fixed input size:

```bash
yolo export model=best.pt format=onnx simplify=True dynamic=False imgsz=512
```

Copy the `.onnx` to the car and set it in
[`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/config/zed_object_detection.yaml`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/blob/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch/config/zed_object_detection.yaml),
the ZED node's last parameter file, so the driver needs no change:

```yaml
    object_detection:
      detection_model: 'CUSTOM_YOLOLIKE_BOX_OBJECTS'    # instead of MULTI_CLASS_BOX_ACCURATE
      custom_onnx_file: '/home/<user>/models/best.onnx' # absolute; empty stops the node
      custom_onnx_input_size: 512                       # the imgsz you exported with
      custom_class_count: 2                             # your model's class count
      class_000: {label: 'person', model_class_id: 0, enabled: true, confidence_threshold: 50.0}
      class_001: {label: 'car',    model_class_id: 1, enabled: true, confidence_threshold: 50.0}
```

Only `class_000` to `class_<count-1>` are read; other per-class keys are in the ZED
wrapper's `custom_object_detection.yaml`. The first launch, on the car, and each change of
weights, builds a TensorRT engine for minutes with no objects published. Check:

```bash
ros2 topic echo /sensing/camera/zedxm/obj_det/objects --field objects
```

### Step 2: Detection Converter

`/sensing/zed_object_converter` turns ZED objects into Autoware's `DetectedObjects`:

| ZED field | Autoware field | rule |
|---|---|---|
| `label`, `sublabel` | `classification` | `label_map` first; then Autoware class names and ZED spellings, case-insensitive (`person` → PEDESTRIAN, `car`, `truck`, `bus`, `bicycle`, `motorbike`, `animal`, …); the built-in `Vehicle` by sublabel; else UNKNOWN |
| `dimensions_3d` (width, height, length) | `shape.dimensions` (x = length, y = width, z = height) | reordered; a box shape |
| `position` | pose position | a non-finite position is dropped, with a throttled warning |
| `confidence` (0-100) | `existence_probability` (0-1) | below 0.4 dropped |

Other class names map through `label_map` entries `"zed_name:AUTOWARE_NAME"`. No launch
file forwards it yet, so turn the stack's converter off with
`use_autoware_converter:=false` and run your own beside the stack:

```bash
ros2 run autoware_zed_converter autoware_zed_converter_node --ros-args \
  -r __node:=zed_object_converter -r __ns:=/sensing \
  -p input_topic:=/sensing/camera/zedxm/obj_det/objects \
  -p output_topic:=/perception/object_recognition/detection/camera_objects \
  -p existence_probability_threshold:=0.4 \
  -p 'label_map:=["cone:UNKNOWN", "rc_car:CAR"]'
```

### Step 3: Tracker Integration

`multi_object_tracker` accepts up to twelve input channels; `lidar_only` uses one, the
merged LiDAR objects. Slots 08 to 12 are never set by Autoware's launch, so the camera can
take slot 08 from the command line:

```bash
just launch "vehicle_id:=my_car \
  input/detection08/objects:=/perception/object_recognition/detection/camera_objects \
  input/detection08/channel:=camera_vru"
```

The channel name must exist in
[`src/launcher/autosdv_launch/config/perception/object_recognition/tracking/multi_object_tracker/input_channels.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/perception/object_recognition/tracking/multi_object_tracker/input_channels.param.yaml).
`camera_vru` may start tracks and trusts class and existence, not size or orientation.
For your own channel, add an entry there ([Parameter File Edits](settings.md#parameter-file-edits)).

A misspelt argument is ignored silently, so check the tracker's entry in a `play_launch dump`
with the same arguments:

```bash
node=/perception/object_recognition/tracking/multi_object_tracker
sed -n "\#^    $node:#,\#^    /#p" tmp/dump.yaml | grep input/detection08
```

!!! warning "Risks of this wiring"
    - A person can produce two tracks (an `UNKNOWN` cluster and a `PEDESTRIAN` camera
      object) that the tracker does not merge. Check in RViz.
    - This wiring was checked with `play_launch dump` only, never driven on a car. Record a
      bag with the detector on and compare against plain `lidar_only` on your route before
      trusting it.

### Custom Detectors

Your own detector uses the same slot, publishing
`autoware_perception_msgs/msg/DetectedObjects` with:

- `header.stamp` the capture time, and a `header.frame_id` with TF to `map`;
- per object, an `existence_probability` and at least one `classification`;
- a position with a normalized quaternion, and `shape.type` `BOUNDING_BOX` with
  x = length, y = width, z = height, all positive.

A 2-D image detector gets its 3-D position from the ZED's depth cloud
(`/sensing/camera/zedxm/point_cloud/cloud_registered`) or by projecting onto the ground.
Publish an empty array when you see nothing.

**Cost.** A detector shares the Orin's GPU with LiDAR perception and CUDA NDT; measure it
with `scripts/profiling/jetson_gpu_sampler.py -o tmp/gpu_on.csv`, detector on and off.

## Custom Nodes beside the Stack

`autosdv.launch.yaml` has no hook for extra nodes; start yours from a second terminal in
the same clone once the stack is up:

```bash
ros2 run my_pkg my_node
ros2 launch my_pkg my_node.launch.xml
```

Use `use_sim_time:=true` on a bag's clock (`just map replay`, `just coss logging-sim`). To
start with the stack, include your launch file from `autosdv.launch.yaml` in your fork.

## Pose Estimator Replacement

A package that provides `launch/pose_estimator.launch.xml` can replace NDT, as the CUDA
matcher does; copy its interface from
[`src/localization/cuda_ndt_matcher/src/cuda_ndt_matcher_launch/launch/pose_estimator.launch.xml`](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6cd9cca6927c58c5c86f8879f775779c830fbff0/src/cuda_ndt_matcher_launch/launch/pose_estimator.launch.xml),
which declares the arguments your launch file receives (`input_pointcloud`,
`input_initial_pose_topic`, `output_pose_with_covariance_topic`, …). Your estimator must
publish `geometry_msgs/msg/PoseWithCovarianceStamped` on the
`output_pose_with_covariance_topic` it is given; the EKF fuses it. Select it with:

```bash
pose_source:=ndt pose_source_package:=my_pose_estimator
```

`pose_source:=ndt` is required, since the plug-in replaces the NDT slot. See
[Localization Methods](../localization-methods.md).

## TensorRT Engines

A new ONNX model of your own is compiled on its first launch, for the exact GPU and
TensorRT version, into an engine next to the `.onnx` file; so build on the car, in a
writable model directory (`just setup-autoware-data`). See
[TensorRT Engines](../../getting-started/installation/recommended.md#tensorrt-engines).
