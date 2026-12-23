# Localization Diagnostics

`ros2 topic hz` says a topic is publishing, not that its pose is right, and localization's
characteristic failure is a stack confidently publishing a wrong pose. The scripts in
[`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization) answer the
questions `ros2` cannot. This page says which question each answers; what to do with the
answers is in [NDT Tuning](./ndt-tuning.md), and each script's options are in its
[README]([[ autosdv_src ]]/scripts/testing/localization/README.md).

## Usage

Every script needs the ROS environment and the workspace on the path:

```bash
source scripts/env.sh
python3 scripts/testing/localization/check_ndt_activated.py
```

Live tools subscribe to a running stack: start it first, then run them in another
terminal. Offline tools read a recorded run directory and need nothing running.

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
| `launch_monitors.sh` | The three monitors at once, in a tmux session. |

```bash
python3 scripts/testing/localization/check_ndt_activated.py --timeout 20
python3 scripts/testing/localization/ndt_quality_report.py --seconds 120 --label res2.0
python3 scripts/testing/localization/ndt_alignment_report.py --seconds 60
python3 scripts/testing/localization/ndt_timeseries.py --seconds 300 -o tmp/ndt
python3 scripts/testing/localization/check_imu_velocity.py --seconds 200
./scripts/testing/localization/launch_monitors.sh
```

- **`check_ndt_activated.py`** exits 0 when the matcher is activated, 1 when not, printing
  why when it can. Initialization also needs an accepted scan: one that transforms to
  `base_link` and reaches `sensor_points.required_distance` (10 m), so a short-range scan
  silently starves it.
- **`ndt_quality_report.py`** omits NVTL on purpose, since NVTL favours settings that make
  the pose worse; see [NDT Tuning](./ndt-tuning.md#nvtl-as-a-convergence-gate).
- **`ndt_alignment_report.py`** measures each scan point's distance to the nearest map point
  at the published pose, separately for parked and moving frames. Unlike NVTL, it does not
  come from the estimator under question.
- **`ndt_timeseries.py`** writes `tmp/ndt.csv` and `tmp/ndt.png` on the simulated clock.
  `iteration_num` at the cap is the earliest warning; `skipping_publish_num` past its limit
  means NDT deactivated and the EKF is dead-reckoning.
- **`check_imu_velocity.py`** checks the IMU's axes (parked, a level IMU reports
  az ≈ +9.81), the scale of each signal against the converged NDT pose (0.90 means the car
  moved 11 % more than the wheels said), and rate and gaps.
- Establish GNSS quality *before* using it as a reference: without RTK it is only a rough
  initialization seed.

## Automated Pose Seeding

A hand-placed initial pose starts each run slightly differently, which looks like a
parameter difference. Capture a pose once and replay it:

```bash
# once: place the pose in RViz, let NDT settle, then capture it
python3 scripts/testing/localization/capture_initial_pose.py COSS

# every run after that
python3 scripts/testing/localization/set_initial_pose.py COSS
```

The pose goes to `data/initial_poses/<name>.yaml`, taken from
`/localization/kinematic_state` after NDT converged. `set_initial_pose.py` calls
`/localization/initialize`, as RViz's 2D Pose Estimate does, with method AUTO, so NDT still
refines the pose against the map. Publishing `/initialpose3d` does **not** initialize
Autoware.

## Offline Run Analysis

```bash
scripts/testing/localization/run-ndt-replay.sh <label>
POSE_SOURCE=ndt scripts/testing/localization/run-ndt-replay.sh builtin
```

This replays the COSS recording, which is parked for 115.7 s and then drives for 41.3 s,
and records every NDT diagnostic topic, the launch output, `/diagnostics`, GNSS and EKF
state into `tmp/ndt-replay/<label>_<timestamp>/`. `just demo run` does the same with data
fetch, pose seed and a metrics report; see [COSS Park Scenario](../running/coss-park-scenario.md).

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

- **Compare two matchers offline**, on exported frames: in a live replay the slower one
  drops scans, its prior goes stale, and a collapse is measured instead of a speed ratio.

    ```bash
    python3 scripts/testing/localization/export_ndt_frames.py --run tmp/demo-runs/<run> --out tmp/ndt-frames.bin
    python3 scripts/testing/localization/ndt_benchmark_report.py gpu=<dir> cpu=<dir>
    ```

- **On a Jetson, use `tegrastats_summary.py`**: `play_launch`'s per-node GPU figures are
  `nan` there, since Tegra lacks NVML. `--skip-seconds 60` excludes map loading and
  TensorRT warm-up.
- **Before widening the crop box, run `map_coverage.py`**: returns beyond the mapped area
  dilute the ones that constrain the pose. `map_agreement.py` then tells a wrong map, where
  several poses see one cell displaced the same way, from foliage, which disagrees at
  random.

## Related

- [NDT Tuning](./ndt-tuning.md): what to do with the answers
- [Maps](./maps.md): validating a map before blaming the matcher
- [Runtime Inspection](../concepts/inspecting.md): the generic `ros2` tools beneath these
