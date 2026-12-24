# Localization Methods

`pose_source` selects how AutoSDV estimates where it is.

```bash
play_launch launch autosdv_launch autosdv.launch.yaml pose_source:=ndt
```

## Method Comparison

| `pose_source` | Estimates from | Map artefact needed | Needs a GPU |
|---------------|----------------|---------------------|-------------|
| `cuda_ndt` *(default)* | 3-D LiDAR scan matched to a point cloud map | PCD | yes |
| `ndt` | the same, on CPU | PCD | no |
| `mcl` | one 2-D `LaserScan` matched to an occupancy grid | occupancy grid | no |

Use `cuda_ndt` on the vehicle with a 3-D LiDAR, `ndt` on a machine without CUDA, and `mcl`
with a 2-D LiDAR, or with a spinning 3-D one and only a floor plan. Compare them in the
[logging simulation](../tutorial/03-logging-simulation.md), where the input is identical
every run.

## `cuda_ndt`: Default

CUDA-accelerated NDT scan matching, maintained by AutoSDV with the standard NDT's
interfaces: 1.3-1.6× faster than the CPU matcher and 57 % less CPU on Jetson, which leaves
the CPU to perception and control.

It is written in Rust. Without the Rust toolchain or `colcon-cargo-ros2` at build time,
colcon skips it **silently**, leaving nothing to launch; see
[the installation troubleshooting](../getting-started/installation/recommended.md#missing-cuda_ndt_matcher-after-a-successful-build).
It also needs a release build, which `just build` gets with `--cargo-args --release`;
without it a scan takes roughly 80 ms instead of 5.

## `ndt`: CPU Fallback

Autoware's built-in OpenMP NDT: same algorithm and map, no GPU. Use it without CUDA, or to
tell whether a problem belongs to the CUDA path.

!!! warning "`pose_source_package` and the empty value"

    `pose_source_package` defaults to `auto`, derived from `pose_source`; set it only for a
    third-party estimator. For built-in NDT pass `pose_source:=ndt`, not an empty
    `pose_source_package`, which `ros2 launch` rejects.

## `mcl`: 2-D Monte Carlo Localization

Localizes a single-plane `LaserScan` against a 2-D occupancy grid. On the Autoware sample
site, against NDT as ground truth, it averaged 0.789 m position error and 0.0159 rad
heading error with a three-ring scan.

### Scan Contract

MCL consumes **one** `sensor_msgs/LaserScan`, in any frame TF connects to `base_link`. The
sensor kit produces the scan, since the right physical plane depends on the sensor and its
mounting; `mcl_scan_normalizer` corrects for the laser's offset from `base_link`.

```bash
# the kit publishes the scan (production)
play_launch launch autosdv_launch autosdv.launch.yaml \
  pose_source:=mcl map_path:=data/my_site

# MCL synthesises one from a 3-D cloud (test scaffolding only)
just coss logging-sim   # then, for MCL: pass pose_source:=mcl scan_source:=test_pointcloud
```

### Scan Production from a 3-D LiDAR

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  publish_scan:=true   # plus scan_ring, or ring_min / ring_max
```

**Use a small group of adjacent rings, not a single ring.** On the sample site three rings
averaged 0.789 m and passed on all five seeds; a single ring, too sparse, averaged 0.992 m
and passed on three. That was a 128-ring VLS128, whose three adjacent rings span 0.22°.
On a 16-ring VLP-16 the rings are 1.33° (Hi-Res) or 2° apart, so a group is far from
flat; the launch file accepts a VLP-16, but MCL has not been measured on one. Start with
the single ring nearest horizontal that `inspect_rings.py` reports.

Only spinning LiDARs have rings of constant elevation. The Robin-W's and Cube1's channel
index is not an elevation, and their narrow view constrains MCL poorly; use them with NDT,
or beside a native 2-D LiDAR.

The right ring depends on the sensor and its mounting, so measure it rather than copying a
number:

```bash
python3 scripts/sensor/inspect_rings.py <bag> --topic <cloud> --height <mounting_h>
```

It reports each channel's elevation, names the horizontal ring, and warns when a ring
points too far up to meet the ground.

### Map and Diagnostics

MCL needs `occupancy_grid.yaml` plus its `.pgm`, not a PCD; see
[Maps](./maps.md#occupancy-grid-generation). The scan normaliser reports a missing scan, a
missing TF, an all-non-finite scan and an out-of-plane mount.

## Mapless Mode

For indoor operation with no map and no localization:

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  use_mapless_mode:=true use_gnss:=false
```

## Related

- [NDT Tuning](./ndt-tuning.md): what to change when the pose is wrong
- [Localization Diagnostics](./localization-diagnostics.md): is it converged, and how well
- [Maps](./maps.md): what each method needs, and how to build it
