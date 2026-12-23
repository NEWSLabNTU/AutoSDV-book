# 10. LiDAR-Camera Calibration

Find where the camera sits relative to the LiDAR (the *extrinsic* calibration): show both
sensors a calibration board, solve with [LCTK](https://github.com/NEWSLabNTU/LCTK), and
write the result into the car's sensor kit. Then measure how much the answer depends on
the number of board positions.

| | |
|---|---|
| **You need** | an AutoSDV car with a ZED X Mini and a LiDAR (Robin-W or VLP-16); a 600 mm solid calibration board with its ArUco sheet; a person to hold it; a laptop with Ubuntu 22.04 and ROS 2 Humble for LCTK |
| **Time** | 30 minutes on the car to record; a few hours at a desk |
| **Builds on** | [Tutorial 8](08-bring-up-sensors.md), [Runtime Inspection](../concepts/inspecting.md), [Camera](../guides/sensor-integration/camera.md), [LiDAR](../guides/sensor-integration/lidar.md) |

## Calibration Target and Frames

Each sensor's pose relative to `sensor_kit_base_link` is stored in the car's
`sensor_kit_calibration.yaml` and published on `/tf_static`. The LiDAR's pose is known;
the camera's is measured here. LCTK solves the transform from **LiDAR coordinates** into
the **camera's optical frame**; combined with the LiDAR's pose and the ZED's fixed
mounting-to-optical offset, it gives the camera link's pose the YAML wants.

![Frame tree: sensor_kit_base_link to the LiDAR frame (known pose) and to zedxm_camera_link (computed), a fixed ZED offset to the optical frame, and the LCTK result from LiDAR to camera optical; axis triads show x forward, z up for the camera link and z forward, x right, y down for the optical frame](../figures/diagrams/calib-frames.webp)

*Solid edges are TF parent-child relationships; the dashed edge is the calibration
constraint, not a TF parent.*

The **camera link** follows ROS's x-forward, z-up convention; the **optical frame** has z
along the optical axis, x right and y down. Confusing them gives a calibration off by a
90° rotation that looks almost right in a single image.

## Step 0: LCTK Installation

On your own computer, following LCTK's
[installation guide](https://github.com/NEWSLabNTU/LCTK/blob/main/book/src/user-guide/installation.md):

```bash
git clone --recurse-submodules https://github.com/NEWSLabNTU/LCTK.git ~/LCTK
cd ~/LCTK
./setup.sh            # review the plan; it installs packages and asks for sudo
just build            # not a raw colcon build
just check sample3-hollow-velodyne && just demo     # the sample recording, end to end
```

The demo's status page is at <http://localhost:8000> and its assisted-capture review at
<http://localhost:8080>. In each new LCTK terminal: `cd ~/LCTK && source install/setup.bash`.

## Step 1: Sensors-Only Launch

On the car, start the sensors and the vehicle description only, as in
[Tutorial 8, Step 3](08-bring-up-sensors.md#step-3-sensors-only-launch):

```bash
cd ~/AutoSDV
just launch "vehicle_id:=car_b launch_system:=false launch_map:=false \
  launch_localization:=false launch_perception:=false launch_planning:=false \
  launch_control:=false launch_system_monitor:=false"
```

Keep `launch_vehicle` on; it publishes `/tf_static`.

### Topics and Frames

In a second terminal, find the inputs and read their frames:

```bash
ros2 topic list -t | grep -E 'sensing/(lidar|camera)'
ros2 topic echo <cloud-topic> --once --field header.frame_id
ros2 topic echo <camera-info-topic> --once
```

| input | type | check |
|---|---|---|
| LiDAR cloud | `sensor_msgs/msg/PointCloud2` | in the **LiDAR's own frame** (not `base_link`), and its rate |
| camera image | `sensor_msgs/msg/Image` or `CompressedImage` | encoding, resolution, frame ID |
| CameraInfo | `sensor_msgs/msg/CameraInfo` | the **same stream** as the image: K, distortion model and D |
| static TF | `/tf_static` | connects the LiDAR frame and `sensor_kit_base_link` |

Do not use `/sensing/lidar/concatenated/pointcloud`: it is already in `base_link`, so a
calibration against it solves a different chain. In RViz, check that the cloud updates,
the image is recognizable, and you can identify the LiDAR frame and the camera optical
frame by their axes.

## Step 2: Board Collection Recording

![The camera's view of a board, near](../figures/labs/lab1/board-near.webp)

*The car's camera view of a calibration board at a near position. A far position covers
less of the image but constrains the rotation better; a good collection has both, across
the whole shared field of view.*

A **Board Placement** is a distinct position and plane orientation of the board. Moving
it, or turning it about the vertical axis, makes a new placement; holding still longer,
or spinning it within its own plane, does not.

1. **Plan nine positions** in a 3 × 3 layout (left, centre and right at near, middle and
   far distance), all within the field of view both sensors share.
2. **At each position**, face the board to the camera, then try **two more yaw angles**
   about the vertical axis.
3. **Hold still** for up to 10 s at each orientation. Keep hands off the ArUco sheet and
   the board face; avoid motion blur, glare and occlusion.
4. **Record a background warm-up** once, with the board out of the LiDAR's view and the
   scene still, for at least 2 s *and* at least the detector's warm-up frame count (20
   frames in the solid-600 presets). The detector learns the empty scene from it.

```bash
ros2 bag record -o ~/calib/bag01 \
  <lidar-cloud-topic> <image-topic> <camera-info-topic> /tf /tf_static
```

Record CameraInfo even when the images are compressed. Stop with Ctrl-C so the bag is
finalized. Do not change the sensor mounting or camera settings between bags, and never
mix bags from different cars.

![The camera's view of a board, far](../figures/labs/lab1/board-far.webp)

*The same board at a far position.*

## Step 3: Recording Verification

```bash
ros2 bag info ~/calib/bag01
```

Check every topic has messages. Then **stop the live sensor launch** (live and recorded
messages would mix) and replay into RViz: every position and yaw should appear, with
CameraInfo and TF.

## Step 4: LCTK Session Configuration

Save `~/calib/session/session.yaml`, with your bag's topics:

```yaml
name: autosdv-calib
description: ZED X Mini to LiDAR, nine positions

data:
  kind: live          # the graph only; the bag is played separately

devices:
  lidars:
    top:
      pointcloud_topic: /sensing/lidar/iv_points   # Robin-W; check yours
  cameras:
    front:
      image_topic: /sensing/camera/zedxm/left/color/rect/image  # check yours

markers:
  calibration_board:
    target_config: $(find-pkg-share lctk_launch)/config/targets/solid_600_aruco_1_v1.json5
    detector_config: $(find-pkg-share lctk_launch)/config/board/solid_600/robin.json5   # velodyne.json5 for a VLP-16
    pairs:
      - [top, front]

sync:
  tolerance_ms: 50
  queue_size: 100
  drop_policy: reject_new

assisted:
  review_archive_path: $(session-dir)/out/detections.json
```

LCTK derives the CameraInfo topic by replacing the image topic's last component with
`camera_info` (`…/left/color/rect/camera_info`, which the ZED wrapper publishes); if your
recording differs, bridge or remap it. Use the **left** stream, since the ZED offset in
Step 7 is the left camera's. For compressed recordings, `image_topic` is the **raw
output** of the bridge in the next step. Leave sensor `qos` unset: the default
BEST_EFFORT subscription receives from either publisher reliability.

```bash
just check ~/calib/session
```

`just check` validates the session, not the bag: compare its topics with
`ros2 bag info` yourself.

## Step 5: Assisted Calibration

A **Detection Pair** is a synchronized camera and LiDAR detection of the board; a
**Capture** is one LCTK keeps, when the board has been still long enough and is a new
placement. Three terminals, in this order:

```bash
# 1: the calibration graph
just solver_mode=assisted enable_judge=false enable_overlay=true run ~/calib/session

# 2: compressed recordings only: decompress to the session's raw topic
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=<recorded-compressed-topic> -r out:=<session-image-topic>

# 3: the bag, background warm-up first
ros2 bag play ~/calib/bag01
```

Captures accumulate across bags while the graph runs; play one bag at a time. **Whenever
you restart the graph, replay the warm-up first.**

Open <http://localhost:8080>. Review each Capture and remove blurred, occluded or
transitional ones. In LCTK's RViz, the overlay projects the LiDAR points onto the image;
the board's edges should line up better as placements accumulate.

!!! warning "The review page has no authentication"
    It listens on `127.0.0.1` by default. Do not expose it on an untrusted network: anyone
    who can reach it can view captures, load archives and trigger exports.

## Step 6: Saving the Result

Stop playback, wait until the Capture count stops changing, then **Export archive…**. The
Detection Archive (`out/detections.json`) holds the Captures and the solved transform in
`transform.rvec` / `transform.tvec` (radians and metres, LiDAR coordinates into the camera
optical frame). Keep it and the bags with the LCTK commit you used. Do not edit or invert
an archive by hand.

## Step 7: Camera Pose Export to AutoSDV

Each car's sensor poses live in its own file:

```
src/param/autoware_individual_params/individual_params/config/<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml
```

The LiDAR entries (`robin_w`, `vlp16`, …) must already be right; the camera entry is
`zedxm_camera_link`. LCTK's exporter composes LiDAR pose, archive transform and ZED
optical offset, and updates only that entry. Preview first:

```bash
ros2 run lctk_autoware_export export \
  --detections ~/calib/session/out/detections.json \
  --target ~/AutoSDV/src/param/autoware_individual_params/individual_params/config/car_b/autosdv_sensor_kit/sensor_kit_calibration.yaml \
  --camera-frame zedxm_camera_link \
  --lidar-frame robin_w \
  --dry-run
```

Then run it without `--dry-run`; it keeps a `.bak` of the YAML on the first write.
`individual_params` is a submodule: commit and push there first, then the pin
([submodule lockstep](../guides/customizing/index.md#submodule-push-order)).

??? note "Doing the composition yourself"
    With $T_{\text{opt}\leftarrow\text{lidar}}$ from the archive (Rodrigues `rvec`,
    `tvec`), $T_{\text{base}\leftarrow\text{lidar}}$ from the YAML, and the ZED's fixed
    $T_{\text{link}\leftarrow\text{opt}}$:

    $$
    T_{\text{base}\leftarrow\text{link}} =
    T_{\text{base}\leftarrow\text{lidar}}\;
    T_{\text{opt}\leftarrow\text{lidar}}^{-1}\;
    T_{\text{link}\leftarrow\text{opt}}^{-1}
    $$

    For the ZED X Mini's left stream, `zedxm_left_camera_frame_optical` relative to
    `zedxm_camera_link` is x −0.010, y 0.025, z 0.016 m, roll −π/2, pitch 0, yaw −π/2
    (from the ZED wrapper's `zed_macro.urdf.xacro`). If the cloud's frame is not the
    YAML's LiDAR link, include the transform between them from the recorded TF. Write
    x, y, z in metres and roll, pitch, yaw in radians, and compare with the exporter's
    preview.

## Step 8: TF Verification

Rebuild so the installed YAML is the edited one, start the stack as in Step 1 (on the
car, or on your computer with sensing off), and ask TF:

```bash
just build
ros2 run tf2_ros tf2_echo sensor_kit_base_link zedxm_camera_link
```

The result should match the YAML (equivalent orientations can print as different Euler
angles). In RViz, with fixed frame `sensor_kit_base_link` and a TF display with names and
axes, the camera's axes should point where the camera does. This verifies the
configuration, not the accuracy; Step 9 measures that.

## Step 9: Experiment: Number of Placements

A transform from one placement is under-constrained rather than obviously wrong. Measure
the effect:

1. Save the full collection as `detections_all.json`. In the review page trim to **six**
   well-spread placements and export; then remove placements (all Captures of each) to
   keep **four**, **two** and **one**, exporting each, and waiting for the estimate to
   recompute before each export. **Load archive…** restores the full collection.
2. Record a **separate held-out collection** with the same rig, with different
   placements, never used for solving.
3. For each candidate, project the held-out board corners from LiDAR coordinates through
   its transform into the image and compare with the camera's detections. Pool the errors
   as an RMS in pixels, **giving each placement equal weight**.

For a corner $\mathbf{p}_l$ in LiDAR coordinates, the candidate's rotation $R$ and
translation $\mathbf{t}$, the camera matrix $K$ and the detected corner $(u^{*}, v^{*})$:

$$
\mathbf{p}_c = R\,\mathbf{p}_l + \mathbf{t},\qquad
\begin{bmatrix}u\\v\\1\end{bmatrix} \propto K\,\mathbf{p}_c,\qquad
e = \left\lVert (u,v) - (u^{*},v^{*}) \right\rVert
$$

LCTK's [extrinsic validation guide](https://github.com/NEWSLabNTU/LCTK/blob/main/book/src/user-guide/extrinsic-validation.md)
gives a command-line contract for this evaluator; writing one is a good exercise. Freeze
each candidate before looking at its error. A lower reprojection error ranks candidates
on that data; it does not prove a calibration correct.

Compare other factors the same way at a fixed placement count: yaw diversity, near-only
against near-and-far, centre-only against the full field of view.

## Troubleshooting

| symptom | cause, or remedy |
|---|---|
| no LiDAR detection of the board | the background warm-up was not replayed first after a graph restart, or was too short; the board out of the LiDAR's range or too oblique |
| no camera detection | the ArUco sheet covered by a hand, glare, motion blur; the wrong target definition |
| detections but no Captures | the board was not still long enough, or the placement is not new; assisted mode declines repeats |
| an estimate wrong by about 90° | the camera link and its optical frame confused in a hand composition |
| the overlay is offset by a constant | the cloud's frame is not the YAML's LiDAR link (a preprocessed cloud in `base_link`) |
| CameraInfo mismatch | the image and CameraInfo from different streams or resolutions; LCTK derives the CameraInfo topic from the image topic |
| no data in the graph | live drivers still running beside the bag, or a RELIABLE subscription against a BEST_EFFORT publisher |
| the TF still shows the old pose | the stack not rebuilt or not restarted after the YAML edit; check the installed file under `ros2 pkg prefix --share individual_params` |
