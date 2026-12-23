# Camera Sensors

Configuration of the ZED X Mini (`camera_model:=zedxm`) and of USB cameras
(`camera_model:=usb`). `camera_model:=none` starts no camera; with `imu_source:=zed` the
ZED then runs for its IMU alone.

Files named here are in
[`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch) unless a path says
otherwise.

## ZED X Mini

| | |
|---|---|
| Connection | GMSL to a ZED Link Duo capture card in the Jetson |
| Software | ZED SDK 5.4.1; see [ZED SDK Installation](../../getting-started/installation/zed-sdk.md) |
| Driver | `zed_components`, in the submodule [`src/sensor_component/external/zed-ros2-wrapper/`](https://github.com/NEWSLabNTU/zed-ros2-wrapper/tree/bb8c6758a0689ae7a54ee4dfb1162851ecb05472) |
| Launch file | `launch/zed_with_object_detection.launch.xml` |
| Mount frame | `zedxm_camera_link`, from the car's `sensor_kit_calibration.yaml` |

### ZED Topics

| Topic | Content |
|---|---|
| `/sensing/camera/zedxm/rgb/color/rect/image` | rectified color image; `/compressed` is appended for the compressed one |
| `/sensing/camera/zedxm/rgb/color/rect/camera_info` | its camera info |
| `/sensing/camera/zedxm/point_cloud/cloud_registered` | colored point cloud |
| `/sensing/camera/zedxm/imu/data` | IMU; see [IMU Sensors](./imu.md) |
| `/sensing/camera/zedxm/obj_det/objects` | detected objects, ZED message type |
| `/perception/object_recognition/detection/camera_objects` | the same objects as Autoware messages |

Images and clouds are published only while something subscribes to them.

### ZED Parameters

The driver loads these files in order, and a later file overrides an earlier one:

| File | Loaded | Content |
|---|---|---|
| `zed_wrapper/config/common_stereo.yaml` | always | settings common to all ZED models |
| `zed_wrapper/config/zedxm.yaml` | always | resolution, frame rate, exposure |
| `config/zed_object_detection.yaml` | with object detection | AutoSDV's detection settings |
| `config/zed_imu_qos.yaml` | always | makes the IMU topic Reliable, as `imu_corrector` requires |

| Parameter | Value | Options |
|---|---|---|
| `general.grab_resolution` | `HD1200` | `HD1200`, `HD1080`, `SVGA`, `AUTO` |
| `general.grab_frame_rate` | 30 | HD1200 and HD1080: 15, 30, 60. SVGA: up to 120 |
| `general.pub_frame_rate` | 0 (the grab rate); 15 with object detection | at most the grab rate |
| `depth.depth_mode` | `NEURAL_LIGHT` | `NONE`, `NEURAL_LIGHT`, `NEURAL`, `NEURAL_PLUS` |
| `depth.point_cloud_freq` | 10; 15 with object detection | at most the grab rate |

`depth_mode: NONE` also turns off positional tracking and object detection.

### Object Detection

`enable_zed_object_detection:=true` or `false` overrides the suite: `robin_zed` and
`vlp32c_zed` turn it on, `vlp16_zed` leaves it off. The settings in
`config/zed_object_detection.yaml`:

| Parameter | Value |
|---|---|
| `object_detection.detection_model` | `MULTI_CLASS_BOX_ACCURATE` (also `_MEDIUM`, `_FAST`) |
| `object_detection.max_range` | 20 m |
| `object_detection.class.<class>.enabled` | people, vehicle, animal |
| `object_detection.class.<class>.confidence_threshold` | 40 for those three |

The SDK 4 parameter names (`model`, `mc_people`, a single `confidence_threshold`) no
longer exist.

### Namespace Workaround

The wrapper's own `zed_camera.launch.py` ignores the namespace of an XML launch file that
includes it. The sensor kit therefore loads the component `stereolabs::ZedCamera` itself,
into the container `/sensing/camera/zedxm/zed_container`. Do the same in a launch file of
your own.

The container is started without `DISPLAY` and `LD_PRELOAD`, because the ZED's capture
library fails to open the camera with a VNC display or VirtualGL loaded.

### ZED Tools

```bash
just tool zed        # the ZED node alone, under the topic prefix /zedxm/zed_node
ZED_Explorer         # live view, from the SDK
ZED_Calibration      # calibration tool, from the SDK
```

## USB Cameras

`camera_model:=usb` starts four `gscam` nodes, one per camera:

| Camera | Device | Image topic | Settings |
|---|---|---|---|
| front | `/dev/video0` | `/sensing/camera/front/image_raw` | `config/usb_camera_front.yaml` |
| rear | `/dev/video1` | `/sensing/camera/rear/image_raw` | `config/usb_camera_rear.yaml` |
| left | `/dev/video2` | `/sensing/camera/left/image_raw` | `config/usb_camera_left.yaml` |
| right | `/dev/video3` | `/sensing/camera/right/image_raw` | `config/usb_camera_right.yaml` |

`camera_info` is beside each image. The front camera's settings are 1920x1080 at 30 Hz,
decoded by the Jetson's hardware decoder. The device is part of each file's
`gscam_config` pipeline: change it there. `v4l2-ctl --list-devices` lists the cameras.

The poses are the `usb_camera_*` entries of `sensor_kit_calibration.yaml`, which are
nominal values.
