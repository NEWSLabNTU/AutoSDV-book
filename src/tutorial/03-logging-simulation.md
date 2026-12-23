# 3. Logging Simulation

The same stack as the last page, with sensing, localization and perception put back,
fed from a recording of a real drive. **The vehicle is no longer told where it is**: it
works that out ten times a second by matching LiDAR returns against a map, and that
estimate can be slow, wrong or lost. This is what [chapter 1](./01-first-run.md) ran
for you.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls style="width: 100%; border-radius: 8px;">
    <source src="../../figures/logging_sim_video/logging-sim.webm" type="video/webm">
  </video>
  <figcaption>Two terminals, then the moment that matters: the stack launches, the recording starts, a pose is clicked in RViz, and the scattered live scan snaps onto the map and stays there as the vehicle drives.</figcaption>
</figure>

## Requirements

The map, [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning), is
committed to the repository. The 2.8 GB recording is not:

```bash
just coss download-rosbag    # once
```

It downloads a 1.6 GiB zip from the lab's Synology Drive with `synology-dl` (installed
with `cargo install`, so [Rust](https://rustup.rs/) must be present), extracts
`data/rosbags/outdoor_20251226_153115`, and verifies its SHA-256. It needs about
4.4 GiB free while it works. Re-running only checks the checksum, so it is safe after
an interrupted download. `just demo run` fetches it too, so you may already have it.

!!! tip "Teaching a class"

    Fifty people pulling 1.6 GiB from one NAS is the slowest part of a workshop. Copy
    the extracted `data/rosbags/outdoor_20251226_153115` directory to each machine
    beforehand; the checksum check then makes `just coss download-rosbag` a no-op.

## Launch

Both terminals need [the environment](../concepts/environment.md).

**Terminal 1, the stack:**

```bash
source install/setup.bash

play_launch launch autosdv_launch logging_simulator.launch.yaml \
  pose_source:=ndt \
  launch_perception:=false
```

Mind the `.yaml`: the `logging_simulator.launch.xml` beside it is Autoware's version
and does not know AutoSDV's sensors. Wait tens of seconds for the 4.9-million-point
map to load before starting the recording; the scan matcher can do nothing until then.

**Terminal 2, the data:**

```bash
source install/setup.bash

ros2 bag play data/rosbags/outdoor_20251226_153115 --clock
```

!!! danger "`--clock` is not optional"

    The stack runs on simulated time from the `/clock` topic. Without `--clock`
    nothing publishes it, the clock never advances, and the system does nothing,
    with no error. This is the most common failure on this page. If nothing
    happens, check:

    ```bash
    ros2 topic echo /clock --once
    ```

??? note "The `just` shortcut"

    ```bash
    just coss logging-sim      # terminal 1, the CPU path by default
    just coss play-rosbag      # terminal 2
    just coss logging-sim gpu  # cuda_ndt and perception, if you have a GPU
    ```

## Running without a Supported GPU

The defaults need a GPU: `pose_source:=cuda_ndt` uses CUDA, and perception loads
TensorRT models. The two arguments in the launch above remove both:

- `pose_source:=ndt` selects Autoware's OpenMP **CPU** scan matcher: slower per scan,
  and correct. On a desktop CPU it held the full 10 Hz, with a driving-phase p95 of
  44 ms against the 100 ms budget. If the pose lags behind the vehicle, the machine
  has run out of budget.
- `launch_perception:=false` publishes empty object lists instead of loading models.
  Localization does not depend on perception.

!!! warning "A GPU newer than the CUDA toolkit fails the same way as no GPU"

    `cuda_ndt` compiles its kernels at run time, so the toolkit must know the GPU's
    architecture. If it does not, the matcher dies at the first scan:

    ```
    thread 'main' panicked at cubecl-cuda-0.8.1/src/compute/context.rs:161:17:
    [Compilation Error]
        nvrtc: error: invalid value for --gpu-architecture (-arch)
    ```

    The launcher still reports every node ready, but nothing downstream publishes,
    not even the EKF. No rebuild fixes it; point the workspace at a toolkit new
    enough for the card (an RTX 5090, sm_120, needs CUDA 12.8):

    ```bash
    just demo check                                  # says whether they agree
    CUDA_HOME=/usr/local/cuda-12.8 direnv reload     # or update-alternatives
    ```

    `.envrc` resolves `CUDA_HOME`, then `CUDA_PATH`, then `/usr/local/cuda`, and
    puts that toolkit's `lib64` on `LD_LIBRARY_PATH`. Without a new-enough toolkit,
    use `pose_source:=ndt`. The vehicle's Jetson Orin is unaffected.

## Initial Pose

NDT refines an estimate; it does not search the whole map, so it needs a start.

- **In RViz**: `2D Pose Estimate`, clicked near where the recording starts.
- **Automatically**: `just coss demo` publishes a known pose 8 seconds into playback,
  which makes its results reproducible.

**Set it while the bag is playing.** The initialiser runs an NDT alignment, which needs
a live scan and a running clock; clicking before the replay does nothing.

!!! tip "Where the recording starts"

    | | x | y | heading |
    |---|---|---|---|
    | the drive's start | −1.84 | −8.28 | ≈ 175° |

    Metres in the `map` frame. Within a couple of metres is enough; the *heading*
    matters most, because a pose facing the wrong way will not converge.

The recording's GNSS is *not* used (`use_gnss:=false`): it is single-point, scatters
about 20 m and disagrees with the direction of travel, so it would seed the vehicle
somewhere different every time.

## Replay Monitoring

!!! warning "The vehicle is parked for the first 116 seconds"

    First motion above 0.2 m/s is at **+116.3 s**; then it drives for 41 seconds at
    up to 1.58 m/s.

**In RViz**, watch the live point cloud against the map. When localization works, the
cloud sits *on* the map, walls on walls; when it fails, the cloud slides or sits at a
constant offset. This is more reliable than any node's self-reported state.

**In a third terminal**:

```bash
ros2 topic hz /localization/pose_estimator/pose_with_covariance
```

Expect ~10 Hz, one pose per LiDAR scan; well below means the matcher is not keeping
up. These scripts check that localization works, not only that the node runs:

```bash
python3 scripts/testing/localization/check_ndt_activated.py
python3 scripts/testing/localization/ndt_quality_report.py
python3 scripts/testing/localization/ndt_alignment_report.py
```

## Results Report

The metrics `just demo run` and these scripts print:

| Metric | Meaning | Healthy |
|---|---|---|
| **NVTL** | how well the scan matched the map | steady, no collapses |
| **TP** | the other match score | steady |
| **`exe_ms`** | time for one scan match | p95 well under 100 ms |
| **iterations** | optimiser steps per match | low single digits |
| **publish gap** | time between poses | ~0.100 s |

!!! warning "Iterations pinned at the limit means no pose at all"

    A frame that reaches `max_iterations` is treated as **not converged** and
    dropped, so no pose is published:

    ```
    The number of iterations has reached its upper limit.
    The number of iterations: 30, Limit: 30.
    ```

    The stack still *looks* localized, because the EKF keeps publishing
    `/localization/kinematic_state` from wheel odometry and IMU. The tell:
    `/localization/pose_estimator/pose_with_covariance` has zero messages while
    `/localization/kinematic_state` has thousands.

Matching costs about twice as much in `track` (moving) as in `init` (parked), so a
marginal machine fails once the vehicle moves, not at startup.

## Troubleshooting

**Nothing happens when the bag plays.** `--clock`; see above.

**The pose never appears, or jumps to the origin.** No initial pose, or one too far
from the truth to converge. Set it again, closer.

**The cloud drifts away from the map partway through.** The match was lost; NVTL
collapses before the drift is visible.

**Topics exist but nothing subscribes.** Compare QoS on both ends:

```bash
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
```

A `RELIABLE` subscriber will not receive from a `BEST_EFFORT` publisher. See
[Runtime Inspection](../concepts/inspecting.md).

**Perception takes minutes to start.** TensorRT is compiling engines. Run
`just setup-autoware-data` then `just build-engines` once; without the first, the
engines are rebuilt on *every* launch.

## Localization Method Comparison

The replay feeds identical input every run, so it is the place to compare methods:

```bash
play_launch launch autosdv_launch logging_simulator.launch.yaml pose_source:=cuda_ndt
play_launch launch autosdv_launch logging_simulator.launch.yaml pose_source:=ndt
play_launch launch autosdv_launch logging_simulator.launch.yaml pose_source:=mcl
```

`mcl` needs an occupancy grid and a 2-D `LaserScan`. See
[Localization Methods](../guides/localization-methods.md).

## Summary

| | Planning simulation | Logging simulation |
|---|---|---|
| Pose | given | **estimated, and it can fail** |
| Objects | placed by you | detected from real returns |
| Sensor data | none | a real recording |
| Hardest part | choosing a good goal | staying localized |

**Next:** [4. Launch Layers](./04-behind-the-recipe.md), what `just demo run`
was doing all along.
