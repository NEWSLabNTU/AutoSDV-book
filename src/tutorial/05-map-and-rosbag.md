# 5. Map and Rosbag Data

You have used the same two data sets three times. This page says what they are.

## Map Directory: [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning)

The name is a historical accident: the directory holds **the complete map of the site**,
and three components each take a different file from it:

```
data/COSS-map-planning/
├── lanelet2_map.osm              590 KB   the road network      → planning
├── pointcloud_map.pcd             78 MB   the 3-D point cloud   → NDT localization
├── occupancy_grid.pgm + .yaml    3.9 MB   the 2-D grid          → MCL localization
├── map_projector_info.yaml                where on Earth this is
├── pointcloud_map_metadata.yaml           how the PCD is tiled
└── autosdv_map.yaml                       provenance
```

The planning simulator read the lanelet2 map and ignored the point cloud; NDT did the
reverse.

### `lanelet2_map.osm`: Road Network

Lanes, their boundaries, stop lines and traffic rules, in OpenStreetMap XML with
lanelet2's extensions. Nodes carry both global and local coordinates:

```xml
<node id="10300004601" lat="25.0202319785" lon="121.54273096174">
  <tag k="local_x" v="304774.8603999999"/>
  <tag k="local_y" v="2768128.0634000003"/>
  <tag k="ele" v="8.9764"/>
</node>
```

Routing runs on this file. A `2D Goal Pose` with no route was outside every lanelet:
the map decided that, not the planner.

### `map_projector_info.yaml`: Map Projection

```yaml
projector_type: TransverseMercator
vertical_datum: WGS84
map_origin:
  latitude: 25.0201
  longitude: 121.5423
  altitude: 25.0
```

This fixes the `map` frame's origin at the COSS site at National Taiwan University.
Every coordinate you have seen, including the seeded pose `(-1.839, -8.280)`, is metres
from that point. It is also what lets a GNSS latitude and longitude be converted into
map-frame metres.

### `pointcloud_map.pcd`: Point-Cloud Map

78 MB, about 4.9 million points, tiled 300 m × 300 m from `[-150, -150]` according to
`pointcloud_map_metadata.yaml`. NDT (Normal Distributions Transform) divides it into
voxels, fits a Gaussian to the points in each, and finds the pose that makes the live
scan most likely under that model.

### `occupancy_grid.pgm` and `.yaml`: 2-D Grid

```yaml
image: occupancy_grid.pgm
resolution: 0.05
origin: [-65.000, -25.000, 0.0]
occupied_thresh: 0.65
free_thresh: 0.196
```

A greyscale image with 5 cm pixels, placed in the map frame by the YAML. Only
`pose_source:=mcl` uses it, matching a single-plane `LaserScan` against it. It was
sliced from a height band of the PCD; choosing that band is the judgement that matters,
since a wrong band gives a grid that looks fine and localizes badly. See
[Maps](../guides/maps.md) to make one for your site.

### Map Validation

```bash
just map check data/COSS-map-planning cuda_ndt
just map check data/COSS-map-planning mcl
```

This checks that the method's files are present and that the occupancy grid is in the
**same frame** as the lanelet2 map. A grid in the wrong frame localizes confidently and
is off by a constant offset.

## COSS Park Recording

```bash
ros2 bag info data/rosbags/outdoor_20251226_153115
```

```
Bag size:   2.8 GiB
Duration:   157.005 s
Start:      Dec 26 2025 15:31:16
Messages:   43538
```

16 topics. The ones that matter:

| Topic | Type | Count | Rate |
|---|---|---|---|
| `/sensing/lidar/velodyne_points` | `PointCloud2` | 1570 | 10 Hz |
| `/sensing/lidar/velodyne_packets` | `VelodyneScan` | 1571 | 10 Hz |
| `/sensing/camera/zedxm/imu/data` | `Imu` | 15463 | ~98 Hz |
| `/vehicle/status/steering_status` | `SteeringReport` | 4710 | ~30 Hz |
| `/vehicle/status/gear_status` | `GearReport` | 4702 | ~30 Hz |
| `/vehicle/status/velocity_status` | `VelocityReport` | 3134 | ~20 Hz |
| `/sensing/gnss/ublox/nav_sat_fix` | `NavSatFix` | 627 | ~4 Hz |

The car carried a Velodyne VLP-32C and a ZED X Mini, whose IMU was recorded. Topic
names follow [Autoware Pipeline and Topic Names](../concepts/autoware-conventions.md):
`/sensing/` for inputs, `/vehicle/status/` for what the vehicle reports.

### Missing Topics

- **No `/tf` or `/tf_static`.** The stack publishes them: the sensor kit description
  gives the sensor-to-`base_link` transforms, and localization gives `map → odom`. A
  replay into a differently configured vehicle therefore uses *that* vehicle's
  geometry; the bag is not self-contained.
- **No camera image**; only the ZED's IMU and health topics were kept.
- `/sensing/gnss/ntrip/rtcm` has **zero** messages: no RTK corrections that day. The
  single-point fix scatters about 20 m, which is normal outdoors without RTK and why
  every demo passes `use_gnss:=false`.

### Drive Profile

- **0-116 s**: parked, sensors running
- **116.3 s**: first motion above 0.2 m/s
- **116-157 s**: a 41-second drive, up to 1.58 m/s

The parked start gives localization an easy period to converge, which is why the
metrics split `init` from `track`.

## Custom Data

```bash
just bag record     # records the outdoor sensor topic set
just bag map my_car # a point cloud map from it, with GLIM
```

`my_car` is the [instance](08-bring-up-sensors.md#step-2-per-car-sensor-configuration)
the recording was made on; its preset tells GLIM which LiDAR to expect. Turning the point cloud into a full map directory with lanes is
[chapter 11](./11-build-the-map.md). Then replay against your own map:

```bash
play_launch launch autosdv_launch logging_simulator.launch.yaml \
  map_path:=/path/to/your/map
```

Validate the map first with `just map check`. More in
[Datasets & Rosbags](../running/datasets.md) and [Maps](../guides/maps.md).

**Next:** [6. play_launch](./06-play-launch.md), the launch runner this book uses.
