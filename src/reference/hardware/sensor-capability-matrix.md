# Sensor Capability Matrix

The LiDAR models side by side: what each publishes, and which part of the stack can use it.
Their configuration is in [LiDAR Sensors](../../guides/sensor-integration/lidar.md); the
suites that select them are in
[Using Sensors](../../guides/sensor-integration/using-sensors.md#sensor-suites).

## LiDAR Hardware

| | Seyond Robin-W | Velodyne VLP-16 | Velodyne VLP-32C | Blickfeld Cube1 |
|---|---|---|---|---|
| `lidar_model` | `robin-w` | `vlp16` | `vlp32c` | `cube1` |
| Type | solid-state | spinning | spinning | solid-state |
| Horizontal field of view | 120° | 360° | 360° | 70° |
| Vertical field of view | unverified: 25° or 70° | 30°, or 20° for the Hi-Res version | 40° | 30° |
| Scan lines | 192 | 16 | 32 | |
| Range | 200 m | 300 m as configured | 300 m as configured | 150 m |

"As configured" is `max_range` in the parameter file, not a measured range; the other ranges
and the Cube1's fields of view are vendor figures. The Robin-W's vertical field of
view is discussed in
[LiDAR Sensors](../../guides/sensor-integration/lidar.md#vertical-field-of-view).

## LiDAR Driver Output

| | Seyond Robin-W | Velodyne VLP-16 | Velodyne VLP-32C | Blickfeld Cube1 |
|---|---|---|---|---|
| Driver | `seyond` | Nebula | Nebula | `blickfeld_driver` |
| Point layout | `PointXYZIRCAEDT` | `PointXYZIRCAEDT` | `PointXYZIRCAEDT` | its own |
| Per-point time | yes | yes | yes | no |
| `channel` field | position in the scan pattern | ring, a constant elevation | ring, a constant elevation | |

## LiDAR Stack Support

| | Seyond Robin-W | Velodyne VLP-16 | Velodyne VLP-32C | Blickfeld Cube1 |
|---|---|---|---|---|
| 3-D NDT (`ndt`, `cuda_ndt`) | yes | yes | yes | yes |
| Deskewing, `pointcloud_backend:=cuda` | yes | yes | yes | no, refused at launch |
| 2-D scan for `pose_source:=mcl` | no | yes | yes | no |

## Selection by Requirement

| You need | Use |
|---|---|
| CUDA sensing and localization end to end | `robin-w`, `vlp16` or `vlp32c` |
| 2-D MCL against an occupancy grid | `vlp16` or `vlp32c`, or a 2-D LiDAR |
| a view all around, for mapping | `vlp16` or `vlp32c` |
