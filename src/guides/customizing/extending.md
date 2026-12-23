# Extending Perception and Localization

Where your own detector, sensor, node or pose estimator plugs into AutoSDV, and what each
must publish to be used. The worked example takes the ZED X Mini's built-in object
detector, swaps in your own YOLO model, and wires its objects into Autoware's tracker so
they reach planning.

## Perception Data Flow

With the default `perception_preset:=lidar_only`, LiDAR objects come from two detectors,
merged into `/perception/object_recognition/detection/objects`, tracked, and published
for planning on `/perception/object_recognition/objects`. Separately, the obstacle
segmentation cloud (`/perception/obstacle_segmentation/pointcloud`) feeds the occupancy
grid (`/perception/occupancy_grid_map/map`) and emergency braking. Planning consumes the
objects, the cloud and the grid, nothing else.

![LiDAR into CenterPoint and clustering, merged into detection/objects, tracked and predicted into object_recognition/objects; the obstacle segmentation cloud and occupancy grid beside them; all three feed planning and AEB; your detector joins at multi_object_tracker with DetectedObjects](../../figures/diagrams/extending-plugins.webp)

There are three places to plug in:

| plug-in point | what you do | consequence |
|---|---|---|
| **before** perception: a new or different sensor | add a driver and feed its cloud or image into sensing | everything downstream works unchanged, if the topic and frame match what sensing expects |
| **into** perception: a new detector | publish `autoware_perception_msgs/msg/DetectedObjects` and make the tracker consume it | the tracker's inputs are chosen by `object_recognition_tracking_multi_object_tracker_input_channels_param_path` in `components/tier4_perception_component.launch.xml` |
| **instead of** perception | `launch_perception:=false launch_empty_objects_publisher:=false`, and your node publishes `/perception/object_recognition/objects` | you must also provide the occupancy grid and the obstacle cloud, or planning and AEB block |

A topic that no node subscribes to is a dead end, however correct its content. Check with
`ros2 topic info -v <topic>` that your output has the subscriber you expect.

## Example: ZED Object Detection with a Custom Model

The ZED X Mini can run an object detector inside the ZED SDK and report 3-D boxes, with
depth from stereo, already tracked. With `sensor_suite:=robin_zed` the detector is **on
by default** (`suite_enable_zed_od` in the sensor kit's `sensing.launch.xml`), and its
output today reaches nothing:

| Source | Publishes | Read by |
|---|---|---|
| ZED SDK detector, in the ZED node | `/sensing/camera/zedxm/obj_det/objects` (`zed_msgs/ObjectsStamped`) | `autoware_zed_converter` |
| `autoware_zed_converter` | `/perception/object_recognition/detection/camera_objects` (`DetectedObjects`) | **nothing**: no Autoware 1.5.0 node subscribes to it |
| LiDAR: CenterPoint + clustering | `/perception/object_recognition/detection/objects` | `multi_object_tracker`, then prediction, then `/perception/object_recognition/objects`, which planning reads |

If you do not use it, turn it off with `enable_zed_object_detection:=false` and give the
GPU back to the rest of the stack.

### Step 1: Custom YOLO Model

The SDK runs a YOLO-like ONNX model itself (`CUSTOM_YOLOLIKE_BOX_OBJECTS`). Export an
Ultralytics model with a fixed input size:

```bash
yolo export model=best.pt format=onnx simplify=True dynamic=False imgsz=512
```

Copy the `.onnx` to the car. The ZED node loads its parameter files in order, the last
one winning; AutoSDV's own
[`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/config/zed_object_detection.yaml`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/blob/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch/config/zed_object_detection.yaml)
comes last, so the ZED driver itself needs no change:

```yaml
    object_detection:
      detection_model: 'CUSTOM_YOLOLIKE_BOX_OBJECTS'    # instead of MULTI_CLASS_BOX_ACCURATE
      custom_onnx_file: '/home/<user>/models/best.onnx' # absolute; empty stops the node
      custom_onnx_input_size: 512                       # the imgsz you exported with
      custom_class_count: 2                             # your model's class count
      class_000: {label: 'person', model_class_id: 0, enabled: true, confidence_threshold: 50.0}
      class_001: {label: 'car',    model_class_id: 1, enabled: true, confidence_threshold: 50.0}
```

Only `class_000` to `class_<count-1>` are read; the other per-class keys are listed in
the ZED wrapper's `custom_object_detection.yaml`. On the first launch the SDK optimizes
the model into a TensorRT engine for this GPU (minutes, during which no objects are
published). Do it on the car, and expect it again whenever the weights change. Check:

```bash
ros2 topic echo /sensing/camera/zedxm/obj_det/objects --field objects
```

### Step 2: Detection Converter

`/sensing/zed_object_converter` turns ZED objects into Autoware's `DetectedObjects`:

| ZED field | Autoware field | rule |
|---|---|---|
| `label`, `sublabel` | `classification` | the `label_map` parameter first; then Autoware class names and their ZED spellings, case-insensitive (`person` → PEDESTRIAN, `car`, `truck`, `bus`, `bicycle`, `motorbike`, `animal`, …); the built-in detector's `Vehicle` by its sublabel; anything else UNKNOWN |
| `dimensions_3d` (width, height, length) | `shape.dimensions` (x = length, y = width, z = height) | reordered; a box shape |
| `position` | pose position | a non-finite position is dropped, with a throttled warning |
| `confidence` (0-100) | `existence_probability` (0-1) | below 0.4 dropped |

A model whose class names are already Autoware names needs no mapping. For others,
`label_map` takes entries `"zed_name:AUTOWARE_NAME"`. No launch file forwards it yet;
without editing a submodule, turn the stack's converter off with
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

`multi_object_tracker` accepts up to twelve input channels. With
`perception_preset:=lidar_only` it reads one: the merged LiDAR objects, clusters included.
Autoware's tracking launch never sets slots 08 to 12, so the camera can take slot 08 from
the command line:

```bash
just launch "vehicle_id:=car_b \
  input/detection08/objects:=/perception/object_recognition/detection/camera_objects \
  input/detection08/channel:=camera_vru"
```

The channel name must exist in
[`src/launcher/autosdv_launch/config/perception/object_recognition/tracking/multi_object_tracker/input_channels.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/perception/object_recognition/tracking/multi_object_tracker/input_channels.param.yaml).
`camera_vru` may start tracks and trusts class and existence, but not size or orientation.
For a channel of your own, add an entry to that file
([Parameter File Edits](settings.md#parameter-file-edits)).

A misspelt argument is ignored silently. Before launching, make a `play_launch dump` with
the same arguments and read the tracker's own entry:

```bash
node=/perception/object_recognition/tracking/multi_object_tracker
sed -n "\#^    $node:#,\#^    /#p" tmp/dump.yaml | grep input/detection08
```

!!! warning "Risks of this wiring"
    - A person can produce two tracks (an `UNKNOWN` cluster and a `PEDESTRIAN` camera
      object) that the tracker does not merge. Check in RViz.
    - Compare against plain `lidar_only` on your route before you trust the change, and
      record a bag with the detector on first, so that you can replay it.

This wiring was resolved with `play_launch dump`, not driven on a car; measure before
relying on it.

### Custom Detectors

Your own detector plugs into the same slot. Publish
`autoware_perception_msgs/msg/DetectedObjects` with:

- `header.stamp` the capture time, and a `header.frame_id` with TF to `map`;
- per object, an `existence_probability` and at least one `classification`;
- a position with a normalized quaternion, and `shape.type` `BOUNDING_BOX` with
  x = length, y = width, z = height, all positive.

A 2-D image detector still needs a 3-D position, from the ZED's depth cloud
(`/sensing/camera/zedxm/point_cloud/cloud_registered`), or by projecting onto the
ground. Publish an empty array when you see nothing, rather than nothing.

**Cost.** A detector shares the Orin's GPU with LiDAR perception and CUDA NDT. Measure
it with `scripts/profiling/jetson_gpu_sampler.py -o tmp/gpu_on.csv`, once with the
detector on and once off, and report the numbers.

## Custom Nodes beside the Stack

There is no generic hook for extra nodes inside `autosdv.launch.yaml`. Start yours from
a second terminal, in the same clone, after the stack is up:

```bash
ros2 run my_pkg my_node
ros2 launch my_pkg my_node.launch.xml
```

Use `use_sim_time:=true` when the stack runs on a bag's clock (`just map replay`,
`just coss logging-sim`). If your node must start with the stack, include your launch file
from `autosdv.launch.yaml` in your fork.

## Pose Estimator Replacement

Localization has a plug-in point: a package that provides
`launch/pose_estimator.launch.xml` can replace NDT. The CUDA matcher uses it; copy its
interface from
[`src/localization/cuda_ndt_matcher/src/cuda_ndt_matcher_launch/launch/pose_estimator.launch.xml`](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6cd9cca6927c58c5c86f8879f775779c830fbff0/src/cuda_ndt_matcher_launch/launch/pose_estimator.launch.xml),
which declares the arguments your launch file receives (`input_pointcloud`,
`input_initial_pose_topic`, `output_pose_with_covariance_topic`, …). Your estimator must
publish `geometry_msgs/msg/PoseWithCovarianceStamped` on the
`output_pose_with_covariance_topic` it is given; the EKF fuses it. Select it with:

```bash
pose_source:=ndt pose_source_package:=my_pose_estimator
```

`pose_source:=ndt` is required: the plug-in replaces the NDT slot. Background:
[Localization Methods](../localization-methods.md).

## TensorRT Engines

Perception's networks run as TensorRT engines compiled for the exact GPU and TensorRT
version, so they are built on the car, not copied from a workstation. The model
directory must be writable (`data/autoware_data`, the default `data_path`):

```bash
just setup-autoware-data     # once per clone, and after an Autoware upgrade
just build-engines           # minutes; run on the car
```

A new ONNX model of your own follows the same rule: the first launch compiles it, and the
engine is written next to the `.onnx` file.
