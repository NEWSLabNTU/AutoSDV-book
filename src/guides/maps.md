# Maps

Different localization methods consume different map artefacts. Handing a method
the wrong one usually fails *quietly* (it localizes badly rather than refusing
to start), which is why this page is mostly about checking.

## Map Requirements per Method

| `pose_source` | Needs | In the map directory |
|---------------|-------|----------------------|
| `cuda_ndt`, `ndt` | a 3-D point cloud map | `pointcloud_map.pcd` |
| `mcl` | a 2-D occupancy grid | `occupancy_grid.yaml` + `occupancy_grid.pgm` |
| any of them | the lanelet2 map, for planning | `lanelet2_map.osm` + the projector info |

A map directory is passed with `map_path`:

```bash
just launch "vehicle_id:=car_b map_path:=data/my_site"
```

### Map Artefact Relationships

They are not three independent things you obtain three independent ways. One of
them is surveyed and the other two are built on top of it:

![How the map files relate: SLAM turns a recorded drive into pointcloud_map.pcd; the occupancy grid is a height slice of it and lanelet2_map.osm is drawn over it by hand; mcl matches the grid, ndt and cuda_ndt match the point cloud, planning follows the lanelet2 map](../figures/diagrams/map-artefacts.webp)

The point cloud is the survey. The occupancy grid is a horizontal slice through
it, which is why [building a grid](#occupancy-grid-generation) below starts from
a PCD. The lanelet2 map is drawn over the cloud by a human deciding where lanes
and stop lines go, and `map_projector_info.yaml` is what ties all of them to a
common frame, georeferenced (`TransverseMercator`, `MGRS`, …) or local
(`Local`), but the same one for every file in the directory.

Which is also why a directory holds more than its name suggests.
[`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) sounds like a planning map, and holds all four:

```text
data/COSS-map-planning/
├── pointcloud_map.pcd            74.7 MB   the survey
├── pointcloud_map_metadata.yaml            which PCD covers which tile
├── lanelet2_map.osm                        lanes, for planning
├── map_projector_info.yaml                 TransverseMercator @ 25.0201, 121.5423
├── occupancy_grid.pgm / .yaml              derived from the PCD, for mcl
└── autosdv_map.yaml                        provenance, optional
```

So a site is mapped once, and the artefacts for each `pose_source` are produced
from that one survey.

## Point Cloud Map Creation

`pointcloud_map.pcd` is the input everything else depends on. It comes from driving the
site with the LiDAR and the IMU running, and putting the recording through a SLAM mapper,
GLIM. The mapper estimates the trajectory, closes loops where the route revisits itself,
and only then stacks the scans into one consistent cloud. Stacking scans at odometry poses
does not work: the drift shows up as doubled walls.

[Tutorial 11](../tutorial/11-build-the-map.md) walks through one map from the drive to the
finished lanes. This section is the reference for its steps. They are set up for the
VLP-16 (car A) and the Robin-W (cars B and C), and GLIM's settings are tuned for indoor
sites driven at walking pace.

| Step | Command | Writes |
|---|---|---|
| sensors on, motor off | `just map stack car_b` | |
| recording, in a second terminal | `just map record --vehicle-id car_b` | `rosbags/map_<date>_<time>` |
| point cloud | `just map glim <bag>` | `<bag>_glim/raw_map.pcd` |
| map directory | `just map downsample <cloud> <map_dir> --voxel 0.1` | `pointcloud_map.pcd`, `map_projector_info.yaml` |
| lanes | [Vector Map Builder](../tutorial/vector-map-builder.md), in a browser | `lanelet2_map.osm` |
| lane check | `just map check-lanelet <map_dir>` | |
| replay against the map | `just map replay car_b <map_dir> <bag>` | a localization report |

### Drive Recording

`just map record` records the raw LiDAR cloud, the ZED's IMU, the wheel speed and the
transforms. It needs `/tf` as well as `/tf_static`: the ZED publishes the position of its
IMU only on `/tf`, and without it GLIM assumes that the IMU sits at the LiDAR.

How you drive decides how good the map can be, and no later processing recovers it:

- **Start where the map's origin should be.** GLIM puts the origin at the car's position
  when the recording begins.
- **Stand still for 10 s at the start and at the end.** GLIM estimates gravity and the
  IMU's bias from those seconds.
- **Drive slowly**, at 0.8 m/s or less, and turn gently.
- **Close the loop twice**, returning to places you have seen from a similar viewpoint. A
  route that never revisits itself cannot be corrected.
- **Avoid moving people and vehicles** where you can. They become smeared ghosts in the
  cloud.

Ctrl-C ends the recording and checks it: topics, IMU rate, transforms, duration, speed and
the still periods. Read the result before leaving the site. `just map check-bag <bag>`
repeats the check.

A general recording works too: `just bag record` keeps the same LiDAR, IMU and transform
topics, and `just bag map car_b` runs GLIM on the newest one.

!!! warning "Robin-W clock"

    The Robin-W stamps its clouds with a clock the car serves over PTP. When the `phc2sys`
    service is down, every cloud is 37 s in the past and GLIM aborts. Check
    `systemctl is-active ptp4l phc2sys` before recording: the stamps are in the bag and
    cannot be repaired.

### Point Cloud Building with GLIM

The `glim` setup step installs GLIM (`./setup.sh --run --only glim`): the build for the
machine's CUDA toolkit, or the CPU build where there is no NVIDIA GPU.

```bash
just map glim rosbags/map_20261221_101500
```

| Written to `<bag>_glim/` | What |
|---|---|
| `raw_map.pcd` | the map with intensity, in GLIM's frame |
| `glim_report.yaml` | the inputs, the LiDAR to IMU transform and its source, timings, size |
| `glim_config/`, `glim_run.log` | the configuration that ran, and GLIM's output |

Options: `--cpu` uses GLIM's CPU modules, `-o DIR` writes elsewhere, `--keep-dump` keeps
GLIM's own result in `glim_dump/`, and `--T-lidar-imu "x y z qx qy qz qw"` replaces a wrong
or missing transform.

Read the `T_lidar_imu` line it prints. `WARNING: T_lidar_imu is identity` means that the
recording had no path from the LiDAR to the IMU, and the map is wrong. Then look at the
cloud in a viewer:

| You see | Cause |
|---|---|
| doubled walls | the loop did not close: drive again, ending where you started |
| a tilted or bent floor | the LiDAR to IMU transform is wrong: check the camera's position in the car's `sensor_kit_calibration.yaml` |
| smeared surfaces | the drive was too fast, or its turns too sharp |

To repair a map by hand instead of driving again, keep the dump and open it in GLIM's
viewer, which can add loop closures, optimize again and export a `.ply`:

```bash
just map glim <bag> --keep-dump
ros2 run glim_ros offline_viewer --map_path <bag>_glim/glim_dump
```

`just map downsample` reads that `.ply` as well.

### Recording and Mapper Output Retention

Keep the bag, not only the map. It is the only artefact that can be processed again with
other settings. GLIM's dump can still be corrected and optimized again. The `.pcd` cannot:
it is a flat list of points, and a seam found in it months later means another trip to the
site.

### Map Directory Assembly

```bash
just map downsample <bag>_glim/raw_map.pcd data/my_site --voxel 0.1
```

This keeps one averaged point per 0.1 m cube and writes `pointcloud_map.pcd`, plus
`map_projector_info.yaml` with `projector_type: Local` if there is none. It fails when the
result is over 50 MB (`--max-mb`). A larger voxel loads faster but averages away the detail
NDT matches against.

`map_projector_info.yaml` declares the frame of every file in the directory:

- `Local`: metres from the map's own origin, for an indoor site. The lanelet2 map's nodes
  must then carry `local_x` and `local_y` tags, which `just map check` verifies, and GNSS
  cannot initialize the pose.
- Georeferenced, as the COSS map is:

    ```yaml
    projector_type: TransverseMercator
    vertical_datum: WGS84
    map_origin:
      latitude: 25.0201
      longitude: 121.5423
      altitude: 25.0
    ```

`pointcloud_map_metadata.yaml` says which file covers which tile. `just map check` requires
it. For a single cloud, write one cell large enough to contain it. The COSS map's is 300 m
square, with its lower corner at (−150, −150):

```yaml
x_resolution: 300.0
y_resolution: 300.0
pointcloud_map.pcd: [-150, -150]
```

The lanes are drawn by hand over the point cloud in
[Vector Map Builder](../tutorial/vector-map-builder.md). For a closed loop, check them and
adjust their speed limits with:

```bash
just map check-lanelet data/my_site                          # one closed loop, limits of 10 km/h or less
just map lanelet-speed data/my_site --corners 4 --straights 8   # km/h; restart the stack to load them
```

## Map Validation

```bash
just map check <map_dir> [pose_source]
just map check data/COSS-map-planning cuda_ndt
just map check data/COSS-map-planning mcl
```

This verifies that the artefacts the given method needs are present, and (the
reason the tool exists) **that the occupancy grid is in the lanelet2 map's
frame**. A grid built in the wrong frame produces a system that starts cleanly,
localizes confidently, and is wrong by a constant offset. That failure class has
cost days; the check takes a second.

Extra flags pass through, for example `--grid-yaml NAME` to check a grid variant
other than `occupancy_grid.yaml`.

### Recording Replay

The best test of a map is to localize on it. Without the car:

```bash
just map replay car_b data/my_site rosbags/map_20261221_101500
```

The recipe starts the logging simulation on the map with the
indoor localization preset and `pose_source:=ndt`, sets the initial pose, plays the
recording, and prints a report of how much of the drive was localized and how well. `KEY:=VALUE` arguments at the end go to the launch, for example
`pose_source:=cuda_ndt`.

The initial pose is the map's origin, which is right for the mapping recording itself. For
a drive that starts elsewhere, give its start: `SEED_POSE="x y yaw" just map replay ...`, in
metres and radians.

## Occupancy Grid Generation

MCL needs a grid, and most sites only have a PCD. Two ways to get one.

### From an Existing PCD Map

```bash
just map grid-from-pcd data/COSS-map-planning
```

Run it **without flags first**. It prints the height distribution of the point
cloud, an estimated ground level and a suggested band, and then refuses to
guess, because the z band is the one judgement that matters and it is not
forgiving. A wrong band yields a valid-looking grid that localizes badly rather
than an error.

Then re-run with the band:

```bash
just map grid-from-pcd data/COSS-map-planning --z-min 9.1 --z-max 9.4
```

This writes `occupancy_grid.pgm` and `occupancy_grid.yaml`, records how the grid
was built in `autosdv_map.yaml`, and validates the result for
`pose_source:=mcl`.

Other flags: `--resolution` (default 0.05 m/px) and `--min-points`, the number
of points that must fall in the band before a cell counts as occupied.

### From a Recorded Drive

```bash
just map grid-from-bag <bag> <map_dir>
```

Accumulates 2-D scans at their ground-truth poses. Here the band is relative to
the *scan plane* rather than to site ground level, so the defaults
(−0.15 … 0.15 m) are meaningful and often correct.

Provenance is recorded in `autosdv_map.yaml` either way, so a grid can always be
traced back to how it was made.

## Z Band Selection

The band is a horizontal slice through the point cloud. You want it:

- **above the ground**, or every cell is occupied
- **below the overhangs** (tree canopy, awnings, ceilings), or you map things
  the LiDAR will not see from the vehicle
- **at roughly the height the scan plane will be**, since that is what the
  particle filter will compare against

A 0.3 m band starting a little above the estimated ground level is a reasonable
first attempt. Then look at the `.pgm`: walls and building faces should be
continuous lines, and open ground should be empty.

## Default Map

`data/COSS-map-planning`, the COSS Park map, is the default for `map_path` and
is what the [simulation guides](../tutorial/02-planning-simulation.md) use.

## Related

- [Localization Methods](./localization-methods.md)
- [Command Reference](../reference/commands.md#map-map-construction-and-validation): every `just map` recipe
- [NDT Tuning](./ndt-tuning.md): once the map exists and NDT is running on it
- [`docs/design/map-handling-per-localization-method.md`]([[ autosdv_src ]]/docs/design/map-handling-per-localization-method.md) in the repository
