# Localization Methods

`pose_source` selects how AutoSDV estimates where it is. The three values differ
in sensors, map artefacts and hardware.

```bash
play_launch launch autosdv_launch autosdv.launch.yaml pose_source:=ndt
```

## Method Comparison

| `pose_source` | Estimates from | Map artefact needed | Needs a GPU |
|---------------|----------------|---------------------|-------------|
| `cuda_ndt` *(default)* | 3-D LiDAR scan matched to a point cloud map | PCD | yes |
| `ndt` | the same, on CPU | PCD | no |
| `mcl` | one 2-D `LaserScan` matched to an occupancy grid | occupancy grid | no |

## `cuda_ndt`: Default

CUDA-accelerated NDT scan matching: 1.3-1.6× faster than the CPU matcher and
57 % less CPU on Jetson, hence the default on a vehicle whose CPU also runs
perception and control. The package, `cuda_ndt_matcher`, is maintained by AutoSDV
rather than upstream Autoware, with the standard NDT's input and output
interfaces.

It is written in Rust. Without the Rust toolchain or `colcon-cargo-ros2` at build
time, colcon skips it **silently**, leaving nothing to launch; see
[the installation troubleshooting](../getting-started/installation/recommended.md#missing-cuda_ndt_matcher-after-a-successful-build).
It also needs a release build, which `just build` gets with `--cargo-args
--release`; without it a scan takes roughly 80 ms instead of 5.

## `ndt`: CPU Fallback

Autoware's built-in OpenMP NDT: same algorithm and map, no GPU. Use it without
CUDA, or to tell whether a problem belongs to the CUDA path.

!!! warning "`pose_source_package` and the empty value"

    `pose_source_package` defaults to `auto`: `cuda_ndt_matcher_launch` for
    `cuda_ndt`, the built-in Autoware NDT otherwise. Set it only for a
    third-party estimator. For built-in NDT pass `pose_source:=ndt`, not an
    empty `pose_source_package`, which `ros2 launch` rejects.

## `mcl`: 2-D Monte Carlo Localization

Localizes a single-plane `LaserScan` against a 2-D occupancy grid instead of a
3-D cloud against a PCD. On the Autoware sample site against NDT ground truth,
five seeds, 3-ring scan source: **mean 0.789 m, p95 2.075 m, mean |yaw| 0.0159 rad**.

### Scan Contract

MCL consumes **one** `sensor_msgs/LaserScan`, in any frame TF connects to
`base_link`, and holds no scan geometry. The sensor kit produces the scan, since
the right physical plane depends on the sensor and its mounting.

```bash
# the kit publishes the scan (production)
play_launch launch autosdv_launch autosdv.launch.yaml \
  pose_source:=mcl map_path:=data/my_site

# MCL synthesises one from a 3-D cloud (test scaffolding only)
just coss logging-sim   # then, for MCL: pass pose_source:=mcl scan_source:=test_pointcloud
```

`mcl_scan_normalizer` resolves the mounting offset. The particle filter treats the
scan as originating *at the particle pose*, so a laser frame 0.5 m forward of
`base_link` would otherwise bias every range by 0.5 m.

### Scan Production from a 3-D LiDAR

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  publish_scan:=true   # plus scan_ring, or ring_min / ring_max
```

**Use a small ring group, not a single ring.** Measured:

| scan source | mean | seed spread | gate | mean \|yaw\| |
|---|---|---|---|---|
| slab, 0.30 m band | 0.821 m | 0.072 | 5/5 | 0.0339 rad |
| 1 ring | 0.992 m | 0.317 | 3/5 | 0.0321 rad |
| **3 rings (70-72)** | **0.789 m** | **0.037** | **5/5** | **0.0159 rad** |

A single ring is a perfect plane but too sparse on a 128-ring spinner. Three
adjacent VLS128 channels span 0.22° (0.23 m at 60 m), *tighter* than the slab they
beat, so no fidelity is traded for density.

### Supported Sensors

**Spinning LiDARs only.** Ring extraction assumes constant-elevation rings, so it
works for `vlp32c`, not the kit's solid-state sensors: Robin-W and Cube1 have a
channel index that is not a fixed elevation, so no ring is a horizontal plane,
and their narrow field of view constrains MCL poorly against a 360° grid anyway.
Use them on the 3-D NDT path, or beside a native 2-D LiDAR.

### Ring Measurement

0.11° channel spacing belongs to one particular VLS128; do not copy a ring
number from this page:

```bash
python3 scripts/sensor/inspect_rings.py <bag> --topic <cloud> --height <mounting_h>
```

It reports per-channel elevation, names the horizontal ring, and warns when a
ring points too far up to meet the ground, as on a low vehicle configured with a
ring aimed at the sky.

### Map and Diagnostics

MCL needs `occupancy_grid.yaml` plus its `.pgm`, not a PCD: build it with
`just map grid-from-pcd` or `just map grid-from-bag`, validate with `just map
check`; see [Maps](./maps.md). The scan normaliser reports a missing scan, a
missing TF, an all-non-finite scan and an out-of-plane mount, failures that were
all previously silent.

## Mapless Mode

Not a `pose_source` but an escape hatch, for indoor operation with no map and no
localization:

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  use_mapless_mode:=true use_gnss:=false
```

It implies no point cloud map.

## Method Selection

- **On the vehicle, outdoors, with a 3-D LiDAR**: `cuda_ndt`.
- **On a laptop without CUDA**: `ndt`.
- **With a 2-D LiDAR, or a spinning 3-D one and only a floor plan**: `mcl`.

Compare them in the [logging simulation](../tutorial/03-logging-simulation.md),
where the input is identical every run.

## Related

- [NDT Tuning](./ndt-tuning.md): what to change when the pose is wrong, and which
  parameter file you are editing
- [Localization Diagnostics](./localization-diagnostics.md): is it converged, and
  how well
- [Sensor Capability Matrix](../reference/hardware/sensor-capability-matrix.md):
  which LiDAR feeds which method
- [Maps](./maps.md): what each method needs, and how to build it
- [The CUDA point cloud pipeline](./cuda-pipeline.md)
- [On the Vehicle](../running/on-the-vehicle.md)
