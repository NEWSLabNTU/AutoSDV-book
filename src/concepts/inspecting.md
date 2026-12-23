# Runtime Inspection

When something does not work, the question is almost always **is it publishing, at
the right rate?** or **why does my subscriber get nothing when the publisher is
there?** These commands answer both. Each needs a terminal with the
[environment](./environment.md) sourced.

## Running Nodes

```bash
ros2 node list
ros2 topic list
```

`ros2 node list` is also the orphan check: after stopping the system, anything
still listed outlived its launcher. For one node's publications, subscriptions and
services:

```bash
ros2 node info /localization/pose_estimator/ndt_scan_matcher
```

## Topic Rates

```bash
ros2 topic hz /sensing/lidar/concatenated/pointcloud
```

The most useful command here: on a vehicle most faults are *rate* faults, data
that arrives slower or burstier than the consumer needs. Known-good numbers:

| Topic | Expected |
|---|---|
| LiDAR point cloud | the sensor's rate: 10 Hz for the VLS128 and Robin-W |
| `/localization/pose_estimator/pose_with_covariance` | matches the LiDAR, since NDT runs per scan |
| IMU | far faster, typically 100-400 Hz depending on source |

It also reports the interval's spread; a correct average with a large spread
usually points at CPU contention, not a slow source.

```bash
ros2 topic bw /sensing/lidar/concatenated/pointcloud   # bandwidth
ros2 topic delay /some/topic                            # header stamp vs now
```

`ros2 topic delay` measures *latency* on messages with a header: use it when the
rate looks fine but data seems stale.

## Connections and QoS

```bash
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
```

With `-v` you get every publisher and subscriber **and the QoS profile of each**,
which answers most "the topic exists but my node sees nothing" problems.

### QoS Incompatibility

Compare the two QoS blocks first. **A RELIABLE subscriber never connects to a
BEST_EFFORT publisher**, with no error, and the LiDAR drivers and the ZED publish
best-effort. Durability is the other trap: the map and `/tf_static` are
TRANSIENT_LOCAL, so a late VOLATILE subscriber waits for a message already sent.
See [About QoS settings](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html);
[Tutorial 7](../tutorial/07-ros2-instrumenting-a-drive.md) diagnoses one by hand.

!!! note "Publish sensor topics best-effort"

    A LiDAR driver publishing RELIABLE was measured here dropping about 60 % of
    its points, because the reliable writer blocked its packet-parsing thread.

## Message Data

```bash
ros2 topic echo /localization/pose_estimator/pose_with_covariance
ros2 topic echo /vehicle/status/velocity_status --once
ros2 topic echo /some/topic --field header.stamp
```

Use `--once` for anything large; a point cloud otherwise floods the terminal. If
`echo` prints nothing, it may have picked an incompatible QoS: try
`ros2 topic echo --qos-reliability best_effort <topic>`.

## Parameters

```bash
ros2 param list /node_name
ros2 param get /node_name parameter_name
ros2 param set /node_name parameter_name value
```

`ros2 param get` confirms that a launch argument reached the node, the end of the
chain in [Launch Files](./launch-files.md).

## Transforms

```bash
ros2 run tf2_tools view_frames        # writes a PDF of the whole TF tree
ros2 run tf2_ros tf2_echo base_link map
```

Missing transforms often make a system run without error and produce nothing
useful; `/tf_static` is easy to omit when recording a bag.

## Diagnostics

Autoware nodes publish health on `/diagnostics`, including "alive but not
converged", the difference between localization running and working:

```bash
ros2 topic echo /diagnostics
```

AutoSDV's localization checks:

```bash
python3 scripts/testing/localization/check_ndt_activated.py    # activated, or merely alive?
python3 scripts/testing/localization/ndt_quality_report.py     # pose quality
python3 scripts/testing/localization/check_imu_velocity.py     # the EKF's two inputs
```

## Web UI

A system started with `play_launch` serves a page with every node's state, logs,
and per-process CPU, memory and GPU. The wrong address shows nothing:

- `http://127.0.0.1:8080`: the `play_launch` default
- `http://localhost:8081`: `just launch`, which passes `--web-addr 0.0.0.0:8081`

## Debugging Order

1. `ros2 node list`: is the node even running?
2. `ros2 topic list`: does the topic exist?
3. `ros2 topic info -v <topic>`: publisher and subscriber, and their QoS
4. `ros2 topic hz <topic>`: arriving, and fast enough?
5. `ros2 topic echo <topic> --once`: is the content sane?
6. `ros2 param get <node> <param>`: did the configuration arrive?
7. `/diagnostics`: does the node itself say it is unhappy?

Most problems are answered by step 3.

## AutoSDV Tools

- [Localization Diagnostics](../guides/localization-diagnostics.md): the scripts
  above and more, such as the scan-to-map residual.
- [Command Reference](../reference/commands.md#tool-development-and-monitoring): `just tool tui` monitors a
  drive and runs initialise/route/engage without RViz; `just tool plotjuggler`
  plots any topic over time.
- When the vehicle stops on its own, echo `/system/fail_safe/mrm_state` and
  `/system/operation_mode/availability`; see [Minimum Risk Manoeuvre](../guides/mrm.md).

## Next

- [Autoware Pipeline and Topic Names](./autoware-conventions.md)
