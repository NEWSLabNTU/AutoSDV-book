# NDT Tuning

NDT, the scan matcher behind `pose_source:=ndt` and `pose_source:=cuda_ndt`, turns a pose
prior, a LiDAR scan and a point cloud map into a corrected pose. When that pose is wrong,
this page says where to look, in order; usually nothing in NDT needs changing.

## Upstream Failures

The matcher ends a chain (TF, IMU, twist, EKF, point cloud preprocessing, map), and fails
*loudly* when an earlier link fails *quietly*: a missing IMU transform, for instance, stops
the EKF, and NDT then scores badly on a stale prior. A parameter tuned to compensate is
wrong once the real fault is fixed. Hence: **prove the chain, then tune the matcher**, the
order below.

## Repeatable Replay

Fix the recording, map, initial pose and set of nodes, then change one thing per run. The
COSS recording is the fixture; the stack runs on simulated time and waits for a bag to
drive its clock, hence two terminals.

```bash
# terminal 1: the stack, waiting on a clock
play_launch launch --web-addr 0.0.0.0:8081 \
  autosdv_launch logging_simulator.launch.yaml \
  map_path:="$PWD/data/COSS-map-planning" \
  pose_source:=ndt launch_perception:=false
```

```bash
# terminal 2: the recording, driving that clock
ros2 bag play data/rosbags/outdoor_20251226_153115 --clock
```

Shortcuts:

```bash
just coss logging-sim        # cpu path (pose_source:=ndt); `gpu` for cuda_ndt
just coss play-rosbag        # --clock is not optional, and the recipe knows it
```

To make runs comparable:

- **Seed the initial pose deliberately**, not with GNSS, whose auto-initialization lands
  about 5 m apart between runs; see
  [Localization Diagnostics](./localization-diagnostics.md#automated-pose-seeding).
- **Turn off what you are not studying**: `launch_perception:=false` removes the TensorRT
  engine build and its GPU contention.
- **Build in release** with `just build`: a debug `cuda_ndt_matcher` is about ten times
  slower and drops scans, which looks like a tuning problem.

## Parameter Files

The two pose sources have separate parameter files with different values; editing the
wrong one is the commonest way to change nothing.

| `pose_source` | Parameter file |
|---|---|
| `ndt` | [`src/launcher/autosdv_launch/config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml) |
| `cuda_ndt` | [`src/localization/cuda_ndt_matcher/src/cuda_ndt_matcher_launch/config/cuda_scan_matcher.param.yaml`](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6cd9cca6927c58c5c86f8879f775779c830fbff0/src/cuda_ndt_matcher_launch/config/cuda_scan_matcher.param.yaml) |
| either, with `localization_preset:=indoor` | [`src/launcher/autosdv_launch/config/localization/indoor/ndt_scan_matcher_builtin.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/localization/indoor/ndt_scan_matcher_builtin.param.yaml) |

The input chain (crop box, voxel grid, random downsample) is split the same way, under a
`pointcloud_preprocessor/` directory beside each of the first two files; the indoor preset
replaces the voxel grid and random downsample files with its own in `indoor/`.
`ndt_param_file:=` and `cuda_ndt_param_file:=` name another file for one run.

With `--symlink-install`, an edit applies at the next launch without a rebuild. Several
files share a basename, so ask the running node what loaded:

```bash
ros2 param get /localization/pose_estimator/ndt_scan_matcher ndt.resolution
ros2 param get /localization/util/crop_box_filter_measurement_range max_x
```

## Diagnosis Order

### 1. Matcher Activation

If initialization fails, NDT stays off with no retry, while the EKF keeps dead-reckoning and
the vehicle still moves on the map, so nothing looks broken. Check that the matcher is
activated, not merely alive:

```bash
python3 scripts/testing/localization/check_ndt_activated.py
```

Exit 0 means activated. Otherwise stop here: no parameter changes anything.

### 2. Prior Chain Health

NDT refines the prior the EKF hands it, and a stale prior degrades the match whatever the
matcher does.

```bash
ros2 topic hz /sensing/imu/imu_data
ros2 topic hz /localization/twist_estimator/twist_with_covariance
ros2 topic hz /localization/kinematic_state
ros2 run tf2_ros tf2_echo base_link <sensor_frame>
python3 scripts/testing/localization/check_imu_velocity.py   # axes, signs, scale, gaps
```

A zero-rate topic or an unresolved TF here is the bug. Read the *other* nodes' logs too
(`play_log/latest/node/*/err`): a missing IMU transform shows only in `imu_corrector`'s
log, while `ndt_scan_matcher` merely reports low scores.

### 3. Independent Pose Quality

NDT's own scores cannot tell whether NDT is right. Use references independent of it:

| Question | Independent reference |
|---|---|
| Is yaw *rotating* correctly? | integrate the gyro over the same window |
| Is yaw *pointing* correctly? | course over ground, on straight segments only |
| Is the distance right? | wheel odometry, and the map's own scale |
| Does the pose fit the world? | scan-to-map nearest-neighbour distance |
| Is the map trustworthy far out? | the same map cell seen from several poses |

Two are scripted:

```bash
python3 scripts/testing/localization/ndt_quality_report.py    # scatter, yaw step, init-to-result
python3 scripts/testing/localization/ndt_alignment_report.py  # scan-to-map residual
```

### 4. Parameters

Change one variable per run. For two confounded causes, cross them in a 2x2: on the COSS
map, crossing resolution against crop range reversed the conclusion either alone supported.

## Metrics

| Number | What it is | Healthy |
|---|---|---|
| published poses | frames that passed the convergence gate | one per scan, so ~10 Hz |
| worst publish gap | the longest silence from the pose estimator | around 0.1 s |
| `initial_to_result_distance` | how far NDT had to move the prior | near zero parked; small and *steady* moving |
| position scatter | per-frame deviation from a locally smoothed path | a pose that jitters against a static map is wrong even when it scores well |
| yaw step | frame-to-frame heading change | no isolated large steps |
| `iteration_num` | optimiser steps per scan | low single digits; pinned at the cap means no pose at all |
| `exe_time_ms` | one scan match | comfortably inside the 100 ms scan period |
| NVTL | mean per-point fit score | above its gate with margin, and nothing more (see below) |

`initial_to_result_distance` is the most informative single number. Near zero parked but
much larger moving puts the problem in the prediction path (twist scale, IMU or an
extrinsic), not the matcher: on the COSS recording, correcting the wheel-speed scale and
the LiDAR mounting yaw brought it from 0.819 m to 0.049 m moving without touching an NDT
parameter.

## NVTL as a Convergence Gate

A frame is published when `nearest_voxel_transformation_likelihood` passes
`converged_param_nearest_voxel_transformation_likelihood`. It is a *gate*, not an accuracy
metric, and maximising it inverts the answer:

- **It rises with `ndt.resolution`** while accuracy falls: on the COSS map, resolution 4.0
  scored higher than 2.0 with five times the position scatter.
- **Wider crop boxes lower it** while improving the pose: widening the crop box halved the
  yaw error.

Rank instead on position scatter, yaw step, `initial_to_result_distance` and publish
continuity. **A low NVTL means a bad prior at least as often as a bad matcher**, so look
upstream first. An absolute score is comparable only within one build: **re-derive a
threshold from the build you are running**, and never carry one across a version, map,
resolution or downsample count.

## Tuning Parameters

| Parameter | Reach for it when | Do not use it to |
|---|---|---|
| `ndt.resolution` | the map's point density genuinely changed | buy NVTL margin |
| `converged_param_nearest_voxel_transformation_likelihood` | you have re-measured the score distribution of *this* build | silence a symptom of a bad prior |
| crop box `min/max_x`, `min/max_y` | the map's far field is measured good and yaw is under-constrained | compensate for a mis-scaled twist |
| `random_downsample_filter.sample_num` | `exe_time_ms` has headroom, or does not | fix an accuracy problem |
| `ndt.max_iterations` | `exe_time_ms` fits the scan period with room to spare | fix non-convergence caused by a stale prior |
| `initial_pose_estimation.particles_num` | Monte Carlo initialization is unreliable | improve tracking |

Keep `ndt.max_iterations` at 30, Autoware's value. Autoware discards a frame that reaches
the cap as not converged, so a low cap (AutoSDV once shipped 15) publishes no pose at all
while the EKF keeps the stack looking localized; the log then says
`The number of iterations has reached its upper limit.`

### Default Values

From the two parameter files; the CUDA file comments each value with its measurements.

| Parameter | `ndt` | `cuda_ndt` |
|---|---|---|
| `ndt.resolution` | 4.0 | 2.0 |
| `ndt.max_iterations` | 30 | 30 |
| `ndt.trans_epsilon` | 0.01 | 0.01 |
| `ndt.step_size` | 0.1 | 0.1 |
| `ndt.num_threads` | 4 | 4 |
| `converged_param_nearest_voxel_transformation_likelihood` | 2.2 | 2.0 |
| `validation.skipping_publish_num` | 5 | 5 |
| `validation.critical_upper_bound_exe_time_ms` | 100.0 | 100.0 |
| `sensor_points.required_distance` | 10.0 | 10.0 |
| `initial_pose_estimation.particles_num` | 200 | 200 |
| crop box `min/max_x`, `min/max_y` | ±40.0 | ±60.0 |
| voxel grid `voxel_size_*` | 0.5 | 0.5 |
| `random_downsample_filter.sample_num` | 2000 | 5000 |

!!! warning "The two resolutions disagree, and the measurement favours 2.0"

    On the COSS map, resolution 2.0 beat 4.0 on every pose-quality metric. `cuda_ndt` ships
    2.0, the built-in `ndt` path still 4.0; tuning the `ndt` path, try 2.0 first.

`cuda_ndt` has four parameters the CPU path lacks:

- `ndt.use_line_search` (`true`): batched parallel line search, which can cut iterations
  by about a quarter.
- `score_estimation.compute_before_scores` (`false`): also scores the scan at the initial
  pose, showing how far NDT moved it, at nearly the cost of a second alignment. Turn it on
  while tuning, then off; while off, both fields report NaN.
- `initial_pose_estimation.yaw_weight_sigma` (`30.0`, degrees): how strongly
  initialization favours the initial heading.
- `batch.*` (`enabled: false`): queue several scans for GPU-parallel alignment.

## Non-Tunable Settings

Measure these rather than search over them; a parameter tuned to compensate for one is
wrong everywhere else.

- sensor extrinsics, in `sensor_kit_calibration.yaml`
- wheel diameter and encoder counts
- the IMU frame and its axis convention
- the map itself

## Common Traps

- **An uncalibrated mounting rotation.** NDT places the sensor correctly, but the heading
  is off by the mounting error on every frame, and the match passes every score check. On
  straights the heading then differs from the course over ground by a constant, and
  `initial_to_result_distance` is elevated only while moving. Distrust a
  `sensor_kit_calibration.yaml` full of zeros.
- **Frame-to-frame statistics hide slow drift**: 30° of yaw error over 10 s is only 0.3° per
  frame. Plot the absolute quantity against time beside an independent reference.
- **Course over ground through a turn** lags the heading and manufactures a bias; compare
  only where |yaw rate| < 2 deg/s.
- **A shared GPU** slowed CUDA NDT from a few milliseconds to 67-83 ms per scan, with
  unchanged iterations and NVTL; a timing regression with unchanged iteration counts
  points outside the algorithm. Check with
  `nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv`.
- **Consumer GNSS is not ground truth.** Without RTK the COSS fix scatters about 20 m:
  check `nav_sat_fix.status` and the RTCM flow before trusting `/sensing/gnss/pose`.
- **A recording bakes in sensor errors.** No parameter undoes a wheel-speed scale error in
  `/vehicle/status/velocity_status`; the fix is on the vehicle.
- **The map's far field is worse than its near field**, and eventually the map ends (on the
  COSS map around 60 m). Before widening the crop box, measure whether the map deserves it
  with `mapcheck/map_coverage.py` and `map_agreement.py`; see
  [Localization Diagnostics](./localization-diagnostics.md).

## Checklist

Before tuning anything:

- [ ] The replay runs end to end and records diagnostics
- [ ] Initial pose seeded deliberately, identical across runs
- [ ] Release build: `just build`, not a hand-rolled colcon without `--cargo-args --release`
- [ ] `check_ndt_activated.py` exits 0
- [ ] IMU topic publishing, and `imu_corrector`'s log is clean
- [ ] Twist publishing, and EKF displacement matches reality over a drive
- [ ] Every sensor TF resolves from `base_link`
- [ ] Parameters read back from the running node, not from the file you edited
- [ ] GNSS quality established before using GNSS for anything
- [ ] GPU not shared with another process, if any timing is to be believed

## Related

- [Localization Diagnostics](./localization-diagnostics.md): every script named here
- [Logging Simulation](../tutorial/03-logging-simulation.md): the replay tuned against here
- Measured results behind this page:
  [`docs/reports/cuda-ndt-coss-replay.md`]([[ autosdv_src ]]/docs/reports/cuda-ndt-coss-replay.md)
  and
  [`docs/reports/localization-open-questions.md`]([[ autosdv_src ]]/docs/reports/localization-open-questions.md)
