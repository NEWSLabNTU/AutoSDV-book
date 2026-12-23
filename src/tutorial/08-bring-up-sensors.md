# 8. Sensor Bring-up

This is the first chapter on the physical car. You power it on, start its sensors and
nothing else, and check each one the way every later chapter will rely on it: the topic
exists, it publishes at the rate it should, its messages name the right frame, and that
frame sits where the sensor really is. The motor is never commanded here; the powertrain
stays switched off throughout.

| | |
|---|---|
| **You will** | power the car's computer, launch the sensors with `vehicle_id:=<car>`, check every sensor's topic, rate and frame, read the sensor kit's TF tree, view the data in RViz, read the wheel speed sensor by hand, record a short bag, and stop the system cleanly |
| **You need** | an AutoSDV car with a charged computer battery (car A: VLP-16 and ZED X Mini; car B or C: Robin-W and ZED X Mini), a stand or box that lifts the wheels off the floor, a laptop that can join the car's Wi-Fi |
| **Time** | about an hour |
| **Builds on** | [play_launch](06-play-launch.md), [ROS 2 Nodes, Topics and Launch](07-ros2-instrumenting-a-drive.md), [Runtime Inspection](../concepts/inspecting.md) |

![Car A, with a Velodyne VLP-16 on its top mount](../figures/vehicles/car-a/front-three-quarter.webp)

*Car A, which carries a Velodyne VLP-16 on its top mount.*

## Sensor Kit

Every sensor follows the same path: a driver turns the device's packets into a ROS 2
message, the message names the frame it was measured in, and the sensor kit's TF tree
says where that frame sits on the car. A topic is only useful when all three are right.

![The sensor kit: LiDAR, ZED X Mini and hall sensor, each through its driver and processing step to the topic the stack reads, and sensor_kit_calibration.yaml becoming /tf_static](../figures/diagrams/sensor-kit.webp)

*The LiDAR raw topic is `/sensing/lidar/iv_points` for the Robin-W and
`/sensing/lidar/velodyne_points` for the VLP-16. Topic names in full are in Step 4.*

## Step 1: Power-on with the Powertrain Off

The car has two batteries: the upper one powers the computer and the sensors, the lower
one powers the motor and steering (see
[Hardware Assembly](../getting-started/hardware-assembly.md)).

1. Put the car on a stand or a box so all four wheels are off the floor.
2. Install the upper battery with its switch **off**, connect it, then switch it on.
3. Leave the lower (powertrain) battery switch **off** for this whole chapter. With it
   off the motor cannot turn, whatever the software does.
4. Wait for the computer to boot. A spinning LiDAR is audible; the Robin-W has no
   moving parts you can hear.

The car runs a Wi-Fi hotspot. Join it from your laptop and log in, normally at
`10.42.0.1`:

```bash
ssh <user>@10.42.0.1
cd ~/AutoSDV
```

You also need the car's desktop for RViz: connect to the same address with RDP
(Remote Desktop Connection, Remmina), or over VNC as described in
[Troubleshooting](#troubleshooting). The car's middleware is pinned to its own
loopback interface, so RViz on your laptop will not see the car's topics; run it on the
car's desktop.

## Step 2: Per-Car Sensor Configuration

`vehicle_id` selects a folder of per-car files in
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>/`. Its
`autosdv.preset.yaml` chooses the sensor suite, and the suite chooses each sensor:

| `vehicle_id` | `sensor_suite` | LiDAR | camera | IMU | GNSS |
|---|---|---|---|---|---|
| `car_a` | `vlp16_zed` | `vlp16` | `zedxm` | the ZED's | off |
| `car_b` | `robin_zed` | `robin-w` | `zedxm` | the ZED's | off |
| `car_c` | `robin_zed` | `robin-w` | `zedxm` | the ZED's | off |

Two more files in that folder matter for this chapter:

- `autosdv_sensor_kit/sensors_calibration.yaml`: `base_link` to `sensor_kit_base_link`
- `autosdv_sensor_kit/sensor_kit_calibration.yaml`: `sensor_kit_base_link` to each
  sensor frame (`vlp16`, `robin_w`, `zedxm_camera_link`, ...)

Open the second file for your car now and read its header comment. It tells you which
entries were measured on that car and which were copied from the kit default.

## Step 3: Sensors-Only Launch

Bring up sensing and the vehicle description (which publishes `/tf_static`), and turn
everything else off:

```bash
just launch "vehicle_id:=car_b launch_system:=false launch_map:=false \
  launch_localization:=false launch_perception:=false launch_planning:=false \
  launch_control:=false launch_system_monitor:=false"
```

Replace `car_b` with your car. `vehicle_id` is required; there is no default, because the
cars differ in their stop PWM. Everything goes inside **one quoted string**.

What this starts, and why each part stays on:

- **sensing**: the LiDAR driver, the ZED, `imu_corrector`, and the passthrough that
  moves the LiDAR cloud into `base_link`.
- **the vehicle** (`launch_vehicle`, left on): the robot description that publishes
  `/tf_static`, and the vehicle interface, whose `velocity_report` node reads the wheel
  speed sensor. Turning `launch_vehicle` off also removes `/tf_static`.

With planning and control off nothing sends a drive command, and with the powertrain
switched off nothing could act on one.

`just launch` opens RViz itself when it is run from a terminal on the car's desktop. Over
SSH it has no display, so it passes `rviz:=false` and you open RViz in Step 6. Either
way, the play_launch web UI at `http://10.42.0.1:8081` lists every node and its log.

Override a single sensor when the car's hardware differs from its preset, for example
`camera_model:=none` or `lidar_model:=vlp16`. See
[Choosing sensors](../running/on-the-vehicle.md#sensor-selection).

??? note "The ZED's object detection is on for `robin_zed`"

    The `robin_zed` suite (cars B and C) turns on the ZED's own object detection, which
    loads a model and publishes the image at 15 Hz. `vlp16_zed` (car A) leaves it off,
    and the image follows the camera's 30 Hz grab rate. Add
    `enable_zed_object_detection:=false` for a lighter sensors-only run.

## Step 4: Topic, Rate and Frame Checks

Open a second terminal on the car (`ssh` again, `cd ~/AutoSDV`, the same environment as
the first) and list what sensing publishes:

```bash
ros2 topic list -t | grep -E '^/(sensing|vehicle/status)'
```

These are the topics this chapter checks:

| sensor | topic | type | `header.frame_id` | rate |
|---|---|---|---|---|
| Robin-W, raw | `/sensing/lidar/iv_points` | `sensor_msgs/msg/PointCloud2` | `robin_w` | 10 Hz (one 100 ms frame) |
| VLP-16, raw | `/sensing/lidar/velodyne_points` | `sensor_msgs/msg/PointCloud2` | `vlp16` | 10 Hz (`rotation_speed: 600` rpm) |
| LiDAR, in `base_link` | `/sensing/lidar/concatenated/pointcloud` | `sensor_msgs/msg/PointCloud2` | `base_link` | the raw rate |
| ZED image | `/sensing/camera/zedxm/rgb/color/rect/image` | `sensor_msgs/msg/Image` | measure | 15 or 30 Hz (Step 3) |
| ZED camera info | `/sensing/camera/zedxm/rgb/color/rect/camera_info` | `sensor_msgs/msg/CameraInfo` | same as the image | same as the image |
| ZED IMU, raw | `/sensing/camera/zedxm/imu/data` | `sensor_msgs/msg/Imu` | measure | about 100 Hz |
| IMU, corrected | `/sensing/imu/imu_data` | `sensor_msgs/msg/Imu` | measure | same as the raw IMU |
| wheel speed | `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | `base_link` | 20 Hz |

For each one that applies to your car, check three things:

```bash
ros2 topic hz /sensing/lidar/iv_points                        # the rate, and its spread
ros2 topic echo /sensing/lidar/iv_points --once --field header.frame_id
ros2 topic delay /sensing/lidar/iv_points                     # stamp age
```

- **Rate.** Let `ros2 topic hz` run for ten seconds. A correct average with a large
  standard deviation is a different problem from a low average; see
  [Runtime Inspection](../concepts/inspecting.md).
- **Frame.** Write down the frame of each row marked *measure*: Step 5 needs them.
- **Stamp age.** `ros2 topic delay` should report a small, steady delay (roughly one
  frame plus transport for a LiDAR). A delay of years or a negative one means the sensor
  stamps its data with its own clock, not the computer's.

The ZED publishes an image only while something subscribes, so a topic that is listed
but silent until you run `ros2 topic hz` on it is normal.

## Step 5: Sensor Kit TF

The robot description loads `sensor_kit_calibration.yaml` for your car and publishes one
static transform per sensor. Check the transform to each frame you found in Step 4:

```bash
ros2 run tf2_ros tf2_echo base_link robin_w             # car B or C
ros2 run tf2_ros tf2_echo base_link vlp16               # car A
ros2 run tf2_ros tf2_echo base_link zedxm_camera_link
ros2 run tf2_ros tf2_echo base_link zedxm_imu_link
```

Each should print a translation and rotation within a second. Compare them with the YAML:
`base_link` to `sensor_kit_base_link` from `sensors_calibration.yaml`, then the sensor's
entry under `sensor_kit_base_link` in `sensor_kit_calibration.yaml`.

To see the whole tree at once:

```bash
cd ~/AutoSDV/tmp && ros2 run tf2_tools view_frames      # writes frames_<date>.pdf
```

Three things are worth knowing when you read it:

- **The Robin-W is mounted with its own axes**: x up, y right, z forward. Its entry
  carries `roll: 3.14159` and `pitch: -1.5708` to turn that into ROS's x forward, y left,
  z up. If the cloud ever looks rotated by 90 degrees, this rotation is the first thing
  to check.
- **The ZED's IMU frame comes from the ZED driver**, not from the YAML. The mount
  (`sensor_kit_base_link` to `zedxm_camera_link`) is in the YAML and the lens geometry in
  the vendor URDF, but the hop from the left camera frame to `zedxm_imu_link` is
  published by the driver on `/tf`. Without it, `imu_corrector` drops every IMU message.
- **Some poses are placeholders.** On cars B and C the LiDAR sits at
  `sensor_kit_base_link`'s origin with only its rotation right. Chapter 10 measures the
  camera relative to the LiDAR; until then, treat any entry the header comment calls
  unmeasured as approximate.

## Step 6: RViz Visualization

On the car's desktop, in a terminal in `~/AutoSDV`:

```bash
just tool rviz
```

The AutoSDV layout's fixed frame is `map`, which nothing publishes in a sensors-only run.
In *Global Options*, set **Fixed Frame** to `base_link`. Then:

1. The **PointCloud2** display on `/sensing/lidar/concatenated/pointcloud` should fill
   in. If it stays empty, set its topic's **Reliability Policy** to *Best Effort*.
2. Add a **TF** display. Each sensor frame should appear on the car, not metres away or
   at the origin of nothing.
3. Add an **Image** display on `/sensing/camera/zedxm/rgb/color/rect/image`.

Then check, by looking, not by reading names:

- The floor in the cloud is **flat and level**, not a tilted or vertical plane.
- Walk in front of the car. You appear along **+x** (the red axis of `base_link`), and
  in the image at the same moment.
- Step to the car's left. You move toward **+y** (green).

A raw cloud viewed in the LiDAR's own frame can look right even when its transform is
wrong. Viewing in `base_link` is what tests the transform.

## Step 7: Wheel Speed Sensor

The hall sensor is powered by the computer, so it works with the powertrain off. In the
second terminal:

```bash
ros2 topic echo /vehicle/status/velocity_status --field longitudinal_velocity
```

It reads `0.0`. Take the car off the stand and push it slowly along the floor: the value
rises while the car rolls and returns to `0.0` within about a second after it stops. On
the stand the suspension drops the wheel away from the sensor, and it reads nothing. The
sensor counts magnets, not direction, so pushing the car backwards also reads positive.
The wheel size and magnet count are in the vehicle interface's
`params/velocity_report.yaml` (`wheel_diameter`, `markers_per_rotation`).

## Step 8: Sensor Recording

Record ten to twenty seconds while you walk around the car. Name the topics so the bag
holds exactly what you checked (replace the LiDAR topic for car A):

```bash
mkdir -p ~/AutoSDV/rosbags
ros2 bag record -o ~/AutoSDV/rosbags/sensors_check \
  /tf /tf_static \
  /sensing/lidar/iv_points /sensing/lidar/concatenated/pointcloud \
  /sensing/camera/zedxm/rgb/color/rect/image/compressed \
  /sensing/camera/zedxm/rgb/color/rect/camera_info \
  /sensing/camera/zedxm/imu/data /sensing/imu/imu_data \
  /vehicle/status/velocity_status
```

Stop it with Ctrl-C, then check that every topic has messages and the counts agree with
the rates from Step 4:

```bash
ros2 bag info ~/AutoSDV/rosbags/sensors_check
```

`/tf` is in the list because of the ZED's IMU hop (Step 5). The compressed image keeps the
bag small; the raw image runs to hundreds of megabytes a minute.

!!! warning "`just bag record` records a fixed list"

    `just bag record` reads its topics from [`scripts/rosbag/outdoor_topics.txt`]([[ autosdv_src ]]/scripts/rosbag/outdoor_topics.txt). Read that
    file before relying on it: if your car's LiDAR topic or `/tf_static` is not in it,
    the bag will not contain them.

## Step 9: Shutdown

Press Ctrl-C in the terminal running `just launch`. play_launch stops the whole process
group. Then check nothing outlived it:

```bash
ros2 node list          # should print nothing
```

Switch the upper battery off before removing it.

## Troubleshooting

| symptom | cause | fix |
|---|---|---|
| the launch fails with an error naming `vehicle_id` | the argument is required | add `vehicle_id:=car_a`, `car_b` or `car_c` inside the quoted string |
| the launch runs with defaults, ignoring your arguments | written as `just launch ARGS="..."` | write `just launch "..."`; the recipe refuses the `ARGS=` spelling |
| a second terminal sees no topics | different middleware or `ROS_DOMAIN_ID` from the launch terminal | open it the same way as the first (`cd ~/AutoSDV`), then `ros2 topic list` again |
| no `/sensing/lidar/iv_points` (Robin-W) | the LiDAR is not reachable | `ping 172.168.1.10`; check the Ethernet cable and the computer's address on that link; read the driver's log in the web UI |
| no `/sensing/lidar/velodyne_points` (VLP-16) | the LiDAR is not reachable, or not sending to this computer | `ping 192.168.10.11` (`sensor_ip` in `VLP16.param.yaml`); check the interface box's power and cable |
| raw LiDAR topic fine, `concatenated/pointcloud` silent | the passthrough cannot transform to `base_link` | `tf2_echo base_link robin_w` (or `vlp16`); if it fails, `launch_vehicle` is off or the description failed to load |
| Robin-W `ros2 topic delay` shows years, or the clock reads December 2022 | the LiDAR has not synchronised its clock to the computer yet | wait about 2.5 minutes after power-on; if it persists, see [`docs/guides/robin_w_ptp.md`]([[ autosdv_src ]]/docs/guides/robin_w_ptp.md) in the AutoSDV repository |
| cloud empty in RViz but `ros2 topic hz` shows 10 Hz | RViz subscribes Reliable, the publisher is Best Effort | set the display's Reliability Policy to Best Effort |
| cloud in RViz is a vertical wall or tilted | wrong rotation for the LiDAR frame | check the sensor's `roll`, `pitch`, `yaw` in your car's `sensor_kit_calibration.yaml` |
| ZED hangs at `=== CAMERA OPENING ===` | an empty or dead `DISPLAY`, or VirtualGL in `LD_PRELOAD`, reaches the camera process | the sensor kit clears both for its ZED container; when running the ZED another way, `unset DISPLAY` first |
| ZED log: `CAMERA STREAM FAILED TO START` or `(Argus) Error Timeout` | the ZED X daemon is stuck | `sudo service zed_x_daemon restart`, wait 25 s, launch again |
| `/sensing/camera/zedxm/imu/data` at 100 Hz, `/sensing/imu/imu_data` silent | no TF to `zedxm_imu_link`, or a QoS mismatch | `tf2_echo base_link zedxm_imu_link`; `ros2 topic info -v /sensing/camera/zedxm/imu/data` should show `RELIABLE`; see [`docs/guides/zed_camera.md`]([[ autosdv_src ]]/docs/guides/zed_camera.md) |
| RViz over VNC shows a black window or crashes | the VNC desktop has no GPU behind it | use TurboVNC with VirtualGL (`./setup.sh --run --only turbovnc-virtualgl turbovnc-xstartup`, once per car), start `vncserver :2`, run `vglrun -d :1 rviz2` |
| `velocity_status` stays 0 while turning the wheel | the hall sensor sees no magnet, or is on another pin | turning the wheel slowly, the LED on the KY-003 should blink once per magnet; the pin is `pin` in `velocity_report.yaml` (BOARD numbering) |
| bag has no LiDAR | `just bag record` used a list without your LiDAR | record with the explicit command in Step 8 |

## Results

You can bring up the car's sensors without driving it, and you have checked each one end
to end: the topic exists, its rate matches the sensor, its frame is the one the sensor kit
describes, and its transform puts the data where the sensor is on the car. You also have a
short bag of all of it, which you can replay at a desk with `ros2 bag play`.

[Chapter 9](09-drive-the-vehicle.md) switches the powertrain on and drives the car for the
first time.
