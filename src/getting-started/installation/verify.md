# Verifying the Installation

Four quick checks that the software is on disk and visible to ROS. None starts a
vehicle stack; [the tutorial](../../tutorial/00-what-you-will-build.md) does.

## 1. Setup Status

```bash
./setup.sh --status
```

Nothing you selected should report as missing; a step you skipped on purpose
(`zed-sdk` with no ZED camera) correctly reports as not installed. It reads the
machine where it can, so where it disagrees with your memory it is usually
right.

## 2. Autoware Location

```bash
ls /opt/autoware/1.5.0/setup.bash      # the environment script
ls data/autoware_data | head           # the writable model tree
```

Both must exist. Without the second, a symlink tree the setup program creates,
perception rebuilds its models on every launch.

## 3. ROS Package Visibility

```bash
source /opt/autoware/1.5.0/setup.bash  # includes ROS 2
source install/setup.bash              # the workspace you just built

ros2 pkg list | wc -l                  # hundreds, not zero
ros2 pkg list | grep autosdv           # this project's packages
ros2 pkg prefix autoware_launch        # Autoware, from the Debian install
```

`grep autosdv` should name the launcher, sensor kit and vehicle packages. If
`ros2` itself is not found, the environment is not sourced; see
[Environment Setup](../../concepts/environment.md).

## 4. Rust Package Build

```bash
ls install/cuda_ndt_matcher
```

This one fails quietly: without the Rust toolchain or the colcon plugin, colcon
skips it and still reports success
([fix](./recommended.md#missing-cuda_ndt_matcher-after-a-successful-build)).

## Demo Check

```bash
just demo check
```

Reports the rosbag, the map, the build, `play_launch`, the CUDA toolkit against
your GPU, and whether a display is available. For failures, see
[Troubleshooting](./recommended.md#troubleshooting).

Then go to [the tutorial](../../tutorial/00-what-you-will-build.md): if its
planning simulation (no sensors, GPU or downloads) drives to a goal, every layer
underneath is sound.
