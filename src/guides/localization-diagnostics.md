# Localization Diagnostics

`ros2 topic hz` says a topic is publishing, not that its pose is right, and localization's
characteristic failure is a stack confidently publishing a wrong pose.

AutoSDV ships nineteen scripts in [`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization), plus two under its
`mapcheck/` subdirectory, that answer the questions `ros2` cannot. This page says which
question each answers; what to do with the answers is in [NDT Tuning](./ndt-tuning.md).

## Usage

Every script needs the ROS environment and the workspace on the path:

```bash
source scripts/env.sh
python3 scripts/testing/localization/check_ndt_activated.py
```

Live tools subscribe to a running stack: start it first, then run them in another
terminal. Offline tools read a recorded run directory and need nothing running.

!!! note "Not run while this page was written"

    The scripts' behaviour below is read from their sources, not from a live
    session. The file names, the options and the topics are verified against the
    tree.

Some numerical scripts re-exec themselves with `PYTHONNOUSERSITE=1` before importing
numpy, deliberately: a `~/.local` numpy shadows the apt numpy that apt's scipy and
matplotlib were built against, and the import error reads like a scipy bug. Nothing is
required of you; it explains the process replacing itself.

## Matcher Activation Check

```bash
python3 scripts/testing/localization/check_ndt_activated.py --timeout 20
```

Exits 0 when `ndt_scan_matcher` is ACTIVATED, 1 when not, printing why when it can, so a
harness can gate on it.

It comes first because the failure hides. `is_activated_` is written *only* by the trigger
service. If initialization throws first (no `map` to `pose.frame_id` TF, map not loaded,
no scan accepted yet), NDT is latched off with no retry, while the EKF dead-reckons,
`/localization/kinematic_state` runs at 40 Hz and the vehicle moves across the map.

"No scan accepted yet" has its own trap: the scan callback returns before registering the
cloud when the sensor-to-`base_link` transform fails, or when the scan's maximum point
distance is under `sensor_points.required_distance` (10 m). A short-range or
untransformable scan silently starves initialization.

## Live Diagnostics

| Script | The question it answers |
|---|---|
| `check_ndt_activated.py` | Is the matcher activated, not merely alive? |
| `ndt_quality_report.py` | Is the pose good: scatter, yaw step, init-to-result, execution time? |
| `ndt_alignment_report.py` | Does the scan actually sit on the map, point by point? |
| `ndt_timeseries.py` | Which signal moved first, when localization walked into a wall? |
| `check_imu_velocity.py` | Are the two signals the prior is built from trustworthy? |
| `monitor_localization.py` | How far apart are the GNSS pose and the NDT pose right now? |
| `monitor_gps.py` | Does GNSS have a usable fix, and where does it put us on the map? |
| `check_map_bounds.py` | Are we inside the mapped area at all? |
| `log_localization_data.py` | Record GNSS and localization to CSV for later. |
| `launch_monitors.sh` | All three monitors at once, in a tmux session. |

### `ndt_quality_report.py`: Pose Quality

```bash
python3 scripts/testing/localization/ndt_quality_report.py --seconds 120 --label res2.0
```

Records for a window and prints metrics NDT does *not* gate on:

- **scatter**: per-frame deviation from a locally smoothed path; a pose jittering against a
  static map is wrong even when it scores well.
- **yaw step**: frame-to-frame heading change; large steps are the flip and slip failures a
  mean score averages away.
- **init to result**: how far NDT moves the prior each frame. Small and steady means a good
  prior; large or growing means a stale one, a fusion problem rather than a parameter.
- **execution time**, exposing a configuration accurate but too slow for the Orin.

It omits NVTL on purpose: NVTL favours coarse voxels and narrow crop boxes regardless of
pose, and this project's tuning study saw both headline conclusions reverse when
re-measured against pose quality. See [NDT Tuning](./ndt-tuning.md#nvtl-as-a-convergence-gate).

### `ndt_alignment_report.py`: Scan-to-Map Residual

```bash
python3 scripts/testing/localization/ndt_alignment_report.py --seconds 60
```

Transforms each scan into the map frame at the currently published pose and measures every
point's distance to the nearest map point. That residual is what "aligned" means, and,
unlike NVTL, it does not come from the estimator under question, so it distinguishes "on
the map" from "confidently on the wrong part of the map".

Stationary and moving frames are reported separately: the former say whether initial
convergence succeeded, the latter whether tracking holds. Options: `--map` (default the
COSS map), `--topic`, `--max-radius`, `--label`.

### `ndt_timeseries.py`: Signal Time Series

```bash
python3 scripts/testing/localization/ndt_timeseries.py --seconds 300 -o tmp/ndt
```

Writes `tmp/ndt.csv` and `tmp/ndt.png`, to find *which* signal moved first when
localization fails. It plots:

- `iteration_num`: hitting `max_iterations` means the optimiser ran out of budget before
  converging, the earliest honest warning.
- NVTL and TP, as a trend against their gate, never as absolute quality.
- `initial_to_result_distance`: a jump means prior and scan disagreed, as in a mis-tracked
  turn.
- `skipping_publish_num`: consecutive rejected results. Past its limit NDT deactivates and
  the EKF dead-reckons in silence.
- yaw rate and speed underneath, to line a divergence up with its manoeuvre.

All on the simulated clock, so the x axis matches bag time and anything else recorded from
the replay.

### `check_imu_velocity.py`: Prior Input Audit

```bash
python3 scripts/testing/localization/check_imu_velocity.py --seconds 200
```

The EKF prior is gyro odometry over IMU and `VelocityReport`; when
`initial_to_result_distance` is large moving and small parked, the problem is here. It
checks three failure modes:

- **Coordinates.** Is the IMU in REP-103 body axes (x forward, y left, z up)? Parked, a
  level REP-103 IMU reports az near +9.81, exposing any sign or axis swap. Yaw rate must
  share the pose's sign convention, or every turn integrates backwards.
- **Scale.** Each signal is integrated over a window where NDT still tracks and compared to
  the map's pose, as a ratio: 1.00 is correct, 0.90 means the vehicle moved 11 % more than
  the wheels said. A few percent is invisible per scan and drags a prior a metre behind over
  a turn.
- **Quality.** Gyro bias and noise at rest, publication rate and gaps; a sagging rate makes
  the EKF extrapolate.

Comparisons use the converged NDT pose, not the EKF output, which is downstream of the
signals under test and would hide a shared error. `--raw-topic` follows `imu_source`.

### GNSS Monitors

```bash
python3 scripts/testing/localization/monitor_gps.py           # fix quality, map-frame coordinates
python3 scripts/testing/localization/monitor_localization.py  # GNSS pose vs NDT pose vs fused state
python3 scripts/testing/localization/check_map_bounds.py      # are we inside the map?
./scripts/testing/localization/launch_monitors.sh             # all three, in tmux
```

`monitor_gps.py` shows raw latitude, longitude and altitude, reported accuracy and
map-frame coordinates; `monitor_localization.py` the 2-D distance, height difference and
heading difference between GNSS and NDT; `check_map_bounds.py` the point cloud map's
extent and the current position's distance from its edges. `log_localization_data.py`
records the same signals to CSV.

Establish GNSS quality *before* using it as a reference; consumer GNSS without RTK is a
rough initialization seed and nothing more.

## Automated Pose Seeding

Tuning compares many runs of one recording, and a hand-placed initial pose starts each
slightly differently, a difference that looks like a parameter difference.

```bash
# once: place the pose in RViz, let NDT settle, then capture it
python3 scripts/testing/localization/capture_initial_pose.py COSS

# every run after that
python3 scripts/testing/localization/set_initial_pose.py COSS
```

The pose goes to `data/initial_poses/<name>.yaml`, taken from
`/localization/kinematic_state` after NDT converged and the EKF settled, not from the raw
click. The file records its source, since the two look identical once saved: under the
planning simulator it is the click reported back as ground truth; under a replay it is NDT
agreeing with the map. Both seed; only the second is a measurement.

`set_initial_pose.py` calls `/localization/initialize`, the service RViz's 2D Pose
Estimate reaches through the ADAPI adaptor. Publishing `/initialpose3d` does **not**
initialize Autoware: `pose_initializer` publishes that topic rather than listening. The
method is AUTO, not DIRECT, so NDT refines the captured pose against the map: a seed, not
an assertion. Options: `--settle` and `--max-drift` on the capture, `--timeout` on the
replay.

## Offline Run Analysis

```bash
scripts/testing/localization/run-ndt-replay.sh <label>
POSE_SOURCE=ndt scripts/testing/localization/run-ndt-replay.sh builtin
```

Replays the COSS recording through a pose estimator and records what separates an
initialization failure from a tracking failure: every NDT diagnostic topic into a rosbag,
the full launch output, and `/diagnostics`, GNSS, EKF and kinematic state for
cross-checking, into `tmp/ndt-replay/<label>_<timestamp>/`. The recording is parked for
115.7 s and drives for the last 41.3 s, so one run covers both phases. Per-node output is in
`play_log/latest/node/<name>/`; read the *other* nodes' logs too.

`just demo run` wraps the same idea with data fetch, pose seed and metrics report, writing
runs to `tmp/demo-runs/` for `just demo report`, `just demo compare` and
`just demo list-runs`.

| Script | The question it answers |
|---|---|
| `summarize_ndt_run.py` | One run's diagnostics, split into initialization and tracking phase. |
| `compare_ndt_runs.py` | Several runs side by side: scatter, yaw jitter, prediction error, score. |
| `ndt_yaw_bias.py` | Is there a constant heading offset, that is, a mounting calibration error? |
| `ndt_benchmark_report.py` | Did two matchers do the same work, and which was faster and cheaper? |
| `export_ndt_frames.py` | Dump the exact (scan, prior) pairs, for an offline matcher comparison. |
| `tegrastats_summary.py` | GPU busy, rail power and CPU load, on a Jetson. |
| `mapcheck/map_coverage.py` | Does the map even extend as far as the crop box? |
| `mapcheck/map_agreement.py` | Where it does cover, does it agree, and is the disagreement the map or the foliage? |

### `summarize_ndt_run.py` and `compare_ndt_runs.py`

```bash
python3 scripts/testing/localization/summarize_ndt_run.py <run_dir>
python3 scripts/testing/localization/compare_ndt_runs.py a=<run_dir> b=<run_dir>
python3 scripts/testing/localization/compare_ndt_runs.py --row a=<run_dir>   # one TSV line
```

The init-versus-track split is the summary's most informative part. Parked, each scan
resembles the last and matching is easy; moving, the same work costs roughly twice as
much, and a marginal machine fails there, not at startup. Reading a run scans a
multi-gigabyte rosbag, so `--row` lets several runs be extracted concurrently, as
`just demo compare` does.

### `ndt_yaw_bias.py`: Heading vs Course over Ground

```bash
python3 scripts/testing/localization/ndt_yaw_bias.py label=<run_bag_dir>
```

Driving straight, heading equals course; a constant difference is a yaw offset between
`base_link` and the sensor NDT localizes, a mounting calibration error that passes every
score check. Turns are excluded, because a finite chord lags the instantaneous heading
through a curve and manufactures a bias. On the COSS recording, straight segments only
moved the estimate from a confounded -11.5 degrees to a clean -12.66.

### `ndt_benchmark_report.py` and `export_ndt_frames.py`

A live replay cannot compare two matchers fairly: the slower misses the scan budget and
drops scans, each leaving a staler prior that scores worse and fails the gate, so a
collapse is measured instead of a speed ratio. `export_ndt_frames.py` writes the exact
(scan, initial guess) pairs the stack used, with the map, into one flat file; feeding that
sequence to each arm offline makes "the same work" structural.

```bash
python3 scripts/testing/localization/export_ndt_frames.py --run tmp/demo-runs/<run> --out tmp/ndt-frames.bin
python3 scripts/testing/localization/ndt_benchmark_report.py gpu=<dir> cpu=<dir>
```

`ndt_benchmark_report.py` reports speed, cost and **equivalence** (iterations and score):
speed means nothing if the two did not converge to the same place.

### Jetson Profiling

```bash
python3 scripts/testing/localization/tegrastats_summary.py <run_dir>/tegrastats.log --skip-seconds 60
```

`play_launch`'s per-node GPU utilisation and power are `nan` on Jetson, since Tegra lacks
NVML; `tegrastats` is the only source. On Orin, power matters: moving NDT to the GPU frees
CPU inside a fixed power envelope, which only the rails can confirm. `--skip-seconds`
excludes map loading and TensorRT warm-up from the steady state.

### Map Checks

```bash
python3 scripts/testing/localization/mapcheck/map_coverage.py --run <run_dir>
python3 scripts/testing/localization/mapcheck/map_agreement.py --run <run_dir>
```

`map_coverage.py` asks, before widening the measurement-range crop box, whether the map
extends that far. A point beyond the mapped area cannot constrain the pose, and since the
downsample filter keeps a fixed point count, unmapped far returns *dilute* the
constraining ones. It is cheap: a footprint test on a 2 m grid, no nearest-neighbour
search.

`map_agreement.py` follows up with a nearest-neighbour pass over several observer poses:

- **Ground or vegetation?** Ground cannot move between mapping and recording, so a
  displaced ground return means the map is wrong there; foliage moves with wind and season
  and disagrees at every range.
- **Warped map or moving foliage?** Several vehicle poses seeing one map cell displaced the
  same way means the map is displaced, as from SLAM drift while mapping; each observer
  seeing something different means noise.

## Scripts by Symptom

| Symptom | Start with |
|---|---|
| No pose on `/localization/pose_estimator/pose_with_covariance` at all | `check_ndt_activated.py` |
| The pose exists but the cloud slides against the map | `ndt_alignment_report.py` |
| The pose jitters while the vehicle is parked | `ndt_quality_report.py` |
| It tracked, then diverged partway through | `ndt_timeseries.py` |
| `initial_to_result_distance` is large while moving, small parked | `check_imu_velocity.py` |
| Heading is off by a constant on straight roads | `ndt_yaw_bias.py` |
| Localization degrades away from the map's centre | `mapcheck/map_coverage.py`, then `map_agreement.py` |
| It works here and not on the vehicle | `tegrastats_summary.py`, then `ndt_benchmark_report.py` |
| Successive runs disagree for no reason you changed | `capture_initial_pose.py` / `set_initial_pose.py` |

## Related

- [NDT Tuning](./ndt-tuning.md): what to do with the answers
- [Localization Methods](./localization-methods.md): `ndt`, `cuda_ndt`, `mcl`
- [Maps](./maps.md): validating a map before blaming the matcher
- [Runtime Inspection](../concepts/inspecting.md): the generic `ros2` tools beneath these
- The scripts' own reference:
  [`scripts/testing/localization/README.md`]([[ autosdv_src ]]/scripts/testing/localization/README.md)
