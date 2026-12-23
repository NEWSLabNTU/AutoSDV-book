# Indoor Course Run

Car B driving an indoor course on its own: every task in a single engagement,
with a peak of 3.7 m/s. The second half of this page gives you a recording and
map of the same course to replay yourself.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video controls muted playsinline preload="metadata"
         poster="../../figures/indoor-course-run/indoor-course-run.jpg"
         style="width: 100%; border-radius: 8px;">
    <source src="../../figures/indoor-course-run/indoor-course-run.webm" type="video/webm">
  </video>
  <figcaption>The whole pass, 2 min 8 s, filmed by a person following the car.
  Recorded by Team 3 of the 2026 NTU Software-Defined Vehicles course and published
  with their permission.</figcaption>
</figure>

## What the Car Does

The stack is the one `just launch vehicle_id:=car_b` starts: a Robin-W LiDAR and
the ZED X Mini's IMU, NDT localization against a point cloud map, Autoware's
planning on a lanelet2 route, and the car's own vehicle interface. One
engagement covers the whole course — 118 s in autonomous mode, with nobody
touching the car.

![The driven path over the point cloud map, coloured by wheel speed](../figures/indoor-course-run/indoor-course-run-path.png)

The course has four tasks along the route:

| | Task | What happened |
|---|---|---|
| 1 | **Parking stop** | slows from 0.69 m/s at 0.89 m/s², stops in the bay, waits 3.9 s, continues |
| 2 | **U-turn** | turns around inside a 4 × 4 m area in 11.3 s |
| 3 | **Obstacle** | a box on the route: stops 2.05 m short of it, waits 3.8 s, then steers 0.34 m aside and passes it |
| 4 | **Speed section** | 23 m straight at 1.56 m/s average and **3.66 m/s** peak, then a controlled stop at the end |

## Replay a Run Yourself

The download is a different run of the same course, by Team 1 of the same
class, also published with their permission: one engagement of 162 s, the same
four tasks, a peak of 2.7 m/s. It is the run to replay because its map is
complete — point cloud and lanelet2 — and NDT holds the pose on it for the
whole lap.

### The Recording

A 175-second rosbag2 (SQLite, 2.9 GB) recorded on the car. It holds the sensor
inputs a replay needs and the stack's own outputs, so you can replay it or plot
it without re-running anything:

| | Topics |
|---|---|
| Sensors | `/sensing/lidar/iv_points` (Robin-W, 10 Hz), `/sensing/imu/imu_data`, `/sensing/camera/zedxm/imu/data`, `/sensing/vehicle_velocity_converter/twist_with_covariance` |
| Vehicle | `/vehicle/status/velocity_status`, `/vehicle/status/steering_status`, `/control/command/control_cmd` |
| Localization | `/localization/kinematic_state`, the NDT pose, iteration count, transform probability and NVTL |
| Planning | `/planning/scenario_planning/trajectory`, the route, velocity and steering factors, `/planning/scenario_planning/max_velocity` |
| Perception | `/perception/object_recognition/objects` |
| Map | `/map/pointcloud_map` (latched, once) |

The map is a folder in the layout every AutoSDV map uses: `pointcloud_map.pcd`
(288 k points), `pointcloud_map_metadata.yaml`, `lanelet2_map.osm` (a 99.4 m
loop) and `map_projector_info.yaml` (a local projection, no GNSS).

### Download

One archive holds both, as `indoor-course-run/bag` and `indoor-course-run/map`:
[`indoor-course-run.tar.zst`](https://newslabn.csie.ntu.edu.tw/drive/d/s/1BDtpPxXF1ip7p5nZlx6GtjzycYBrDFW/_-fuQFgrZUE1Leodd-a6N5X6SWo-X0eA-jbFAIkSawQ0) — 2.2 GB, 2.9 GB unpacked.

```bash
cd ~/AutoSDV/data
# after downloading indoor-course-run.tar.zst here:
echo "6a0a7f7855da193599821672c740c39aca4f9ff99d6022684b81696ef3318743  indoor-course-run.tar.zst" | sha256sum -c
tar -I zstd -xf indoor-course-run.tar.zst
```

### Replay It

The replay runs the logging simulation on the map with the indoor localization
settings, feeds it the bag's sensor topics, seeds the pose at the map origin
(where the lap starts), and writes a localization report when the bag ends:

```bash
just map replay car_b data/indoor-course-run/map data/indoor-course-run/bag
```

It takes a few minutes: the map settles for 25 s, then the bag plays at real
time. What a good replay looks like — this is the run on an amd64 workstation
with `pose_source:=ndt`:

```
Localization: data/indoor-course-run/bag_replay_<stamp>
  duration_s         160.0
  localized_share    1.0
  nvtl_median        3.101
  nvtl_min           1.938
  nvtl_gate          2.0
  scan_to_map        {'scans': 289, 'median_m': 0.1759, 'p90_m': 0.3335, 'points_on_map': 1.0}
```

NDT holds the pose for the whole lap, and the scans sit within 0.18 m of the
map's surfaces at the median. The minimum NVTL dips just under the 2.0 gate for
a moment and recovers without help.

Set `RVIZ=false` for a headless run and `KEEP_UP=true` to leave the stack up
afterwards. What the report's numbers mean is in
[Localization Diagnostics](../guides/localization-diagnostics.md).

## Related

- [13. Route Planning and Autonomous Driving](../tutorial/13-ndt-lap.md) builds this kind of lap step by step
- [14. Obstacle Detection and Stopping](../tutorial/14-stop-for-an-obstacle.md) covers the obstacle task
- [COSS Park Scenario](coss-park-scenario.md) replays an outdoor drive the same way
