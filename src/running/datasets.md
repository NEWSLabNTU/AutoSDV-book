# Datasets and Rosbags

The recordings you can replay, how to get them, and what your own recordings contain.

## COSS Park Test Bag

| | |
|---|---|
| Path | `data/rosbags/outdoor_20251226_153115` |
| Content | 157 s at COSS Park: parked for 115.7 s, then a 41 s drive at up to 1.58 m/s |
| Size | 1.6 GiB to download, 2.8 GiB unpacked, about 4.4 GiB needed in between |
| Map | [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning), in the repository |

```bash
just coss download-rosbag
```

The recipe verifies the recording's SHA-256. When the recording is already there it checks
it and exits. It installs `synology-dl` with `cargo` if that is missing, so Rust must be
present. `just demo run` fetches the recording by itself.

## Indoor Course Run

| | |
|---|---|
| Path | `data/indoor-course-run/{bag,map}` once unpacked |
| Content | 175 s on car B indoors: one autonomous lap, Robin-W LiDAR, NDT on a point cloud map |
| Size | [2.2 GB to download](https://newslabn.csie.ntu.edu.tw/drive/d/s/1BDtpPxXF1ip7p5nZlx6GtjzycYBrDFW/_-fuQFgrZUE1Leodd-a6N5X6SWo-X0eA-jbFAIkSawQ0), 2.9 GB unpacked |
| Map | in the archive: point cloud and lanelet2 |

[15. Integration Test: The Full Course](../tutorial/15-integration-test.md) has the
checksum, the course in the simulator and the replay command.

## Leo Drive Bus-ODD Dataset

An Autoware Foundation dataset with camera streams. The tools are in the
[`scripts/leodrive-bus-launch`](https://github.com/jerry73204/leodrive-bus-launch/tree/02f76abfbf6f1ae698ebe4c47c06f6d0a63aa671) submodule.

| Sensor | Model | Count |
|--------|-------|-------|
| LiDAR | Velodyne VLP16 | 1 (front) |
| LiDAR | Velodyne VLP32C | 2 (left, right) |
| Camera | Lucid Vision Triton 5.4 MP | 3 |
| GNSS/INS | Applanix POS LV 120 | 1 |

```bash
cd scripts/leodrive-bus-launch
just setup          # Python tools, message packages, download (~10.9 GB), migration
just play data/all-sensors-bag1_migrated
```

The migration rewrites the bags from the `autoware_auto_*` message types to the
`autoware_*` types of Autoware 1.5.0. Play the `_migrated` bags.

## Your Recordings

```bash
just bag record                 # to rosbags/outdoor_<date>_<time>
just bag play                   # the newest rosbags/outdoor_*, with --clock
just bag map car_b              # a GLIM point cloud map from the newest recording
```

`just bag record` records the topics in [`scripts/rosbag/outdoor_topics.txt`]([[ autosdv_src ]]/scripts/rosbag/outdoor_topics.txt), plus `/clock`:

| Group | Topics |
|---|---|
| LiDAR, as the driver publishes it | `/sensing/lidar/iv_points`, `/sensing/lidar/velodyne_points`, `/sensing/lidar/velodyne_packets` |
| Transforms | `/tf_static`, `/tf` |
| ZED | `/sensing/camera/zedxm/imu/data`, joint states, status, description |
| GNSS | the u-blox fix, velocity and NMEA topics, `/sensing/gnss/ntrip/rtcm` |
| Vehicle | `/vehicle/status/*`, `/vehicle/engage`, `/vehicle/doors/status` |

A topic nobody publishes is absent from the bag. Camera images and
`/sensing/lidar/concatenated/pointcloud` are not recorded: the logging simulation computes
the concatenated cloud from the raw one.

### Replay in the Logging Simulation

A recording needs the raw LiDAR cloud, the IMU, `/vehicle/status/velocity_status` and
`/tf_static`. Name the car that made it, its sensor suite, and your map:

```bash
just map check /path/to/your/map cuda_ndt
play_launch launch autosdv_launch logging_simulator.launch.yaml \
  vehicle_id:=car_b sensor_suite:=robin_zed map_path:=/path/to/your/map
```

- Play with `--clock`. The simulation runs on simulated time, and without a clock nothing
  happens and no error appears.
- Leave `/tf` out, with `ros2 bag play <bag> --clock --topics <topic> ...`: it also holds
  the recorded stack's own `map` to `base_link` transforms. `just bag play` does not leave
  it out.
- Check `ros2 bag info <bag>` when a replay does nothing.

For an indoor map made with GLIM, `just map replay car_b <map_dir> <bag>` does all of this:
it starts the stack with the indoor preset, leaves `/tf` out, sets the initial pose, records
the localization output and prints a report. See
[Recording Replay](../guides/maps.md#recording-replay).

[Map and Rosbag Data](../tutorial/05-map-and-rosbag.md) covers bags in general, and
[Maps](../guides/maps.md) covers making a map.
