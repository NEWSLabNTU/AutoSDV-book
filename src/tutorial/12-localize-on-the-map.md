# 12. NDT Localization

Does the car localize on the map from [Tutorial 11](11-build-the-map.md)? Find out
without driving: replay the mapping bag through the stack, let NDT match every scan
against the map built from it, and read a report of how well it held.

| | |
|---|---|
| **You need** | the map folder and the mapping bag from Tutorial 11; any AutoSDV machine with an NVIDIA GPU (no car) |
| **Time** | under an hour |
| **Builds on** | [Tutorial 11](11-build-the-map.md), [Logging Simulation](03-logging-simulation.md), [NDT Tuning](../guides/ndt-tuning.md), [Localization Diagnostics](../guides/localization-diagnostics.md) |

Run the commands from the root of your AutoSDV clone with `direnv` loaded, as in
Tutorial 11's [Commands and Folders](11-build-the-map.md#commands-and-folders).

## Step 1: Bag Replay

This is the [logging simulation](03-logging-simulation.md) on your own data: the stack
runs on the bag's clock, with no sensor drivers and no vehicle interface. One command
does the run; name the instance that recorded the bag (`my_car` in Tutorial 11):

```bash
just map replay my_car $HOME/maps/corridor rosbags/map_20261120_101500
```

The recipe:

1. starts the stack on your map with the indoor localization settings, and RViz when
   the terminal has a display;
2. waits about half a minute for the map to load;
3. records the localization output beside the bag;
4. plays the bag's raw LiDAR, IMU and wheel speed, and sets the initial pose while the
   car in the bag still stands on the start mark;
5. stops everything when the bag ends, and prints the report.

These are the settings [Tutorial 13](13-ndt-lap.md#indoor-launch-settings) drives with:
Autoware's built-in NDT and the `indoor` preset.

!!! tip "The commands behind it"
    `DRY_RUN=1 just map replay ...` prints the launch, record, play and report commands
    without running them.

## Step 2: Initial Pose

The recipe seeds NDT with the map origin, facing +x; the position is right because a
GLIM map's origin is where the recording began. **Check the heading** against the
*start direction* hint of Tutorial 11's [loop check](11-build-the-map.md#loop-check).
If it is not +x, or a bag starts elsewhere, give the pose yourself: x and y in metres
and the heading in radians, in the map's frame.

```bash
SEED_POSE="0 0 3.14" just map replay my_car $HOME/maps/corridor BAG       # facing -x
SEED_POSE="1.0 -0.5 0" just map replay my_car $HOME/maps/corridor BAG     # starts elsewhere
```

With `SEED_POSE=none` you set the pose with *2D Pose Estimate* in RViz, while the car in
the bag stands still: Autoware refuses an initial pose until the wheel speed has been
zero for 3 s. `RATE=0.5` plays at half speed, doubling the time you have.

## Step 3: NDT Score

Watch the scan settle onto the map's walls and follow the drive. NDT's score, NVTL,
rises as the scan fits better. From a second terminal:

```bash
ros2 topic echo /localization/pose_estimator/nearest_voxel_transformation_likelihood
```

## Step 4: Localization Report

When the bag ends, the report appears:

```text
Localization: .../rosbags/map_20261120_101500_replay_20261121_143000
  duration_s         <seconds over which NDT published>
  localized_share    <share of 0.5 s bins with NVTL >= 2.0, from 0 to 1>
  nvtl_median        <median NVTL>
  nvtl_min           <lowest NVTL>
  nvtl_gate          2.0
  scan_to_map        {'scans': <n>, 'median_m': <m>, 'p90_m': <m>, 'points_on_map': <0 to 1>}
  report: .../rosbags/map_20261120_101500_replay_20261121_143000/localization.yaml
```

| measure | what it says |
|---|---|
| `localized_share` | the fraction of 0.5 s bins in which NDT scored at least the gate, NVTL ≥ 2.0. A bin without NDT output counts as not localized. Expect a value close to 1 |
| `nvtl_median`, `nvtl_min` | NDT's score over the drive. The median should be well above the gate; a brief dip is normal. NVTL depends on NDT's voxel size, so compare scores only between runs with the same settings |
| `scan_to_map` | one scan every 0.5 s placed at the estimated pose; `median_m` and `p90_m` are distances from scan points to the nearest map point, `points_on_map` the share of a scan's points that lie on the map |

A low share or a large distance points at the map (doubled or smeared walls, too coarse
a voxel), the initial pose, or a stretch with little to match: a long featureless wall is
weak along its own direction.

!!! tip "Comparison of two settings"
    Arguments after the bag go to the launch and override the recipe's, so one bag can
    judge two setups: `just map replay my_car $HOME/maps/corridor BAG
    pose_source:=cuda_ndt` runs the CUDA matcher. Each run writes its own report.

## Results

A `localization.yaml` saying how well the car localizes on your map. Next,
[Tutorial 13](13-ndt-lap.md) plans a route on the lane loop and drives it.

## Troubleshooting

| symptom | probable cause, or remedy |
|---|---|
| *no metadata.yaml* | the recording was not closed properly; the folder is not a complete bag |
| *BAG has no /sensing/lidar/...* | the bag came from a car with another LiDAR; name the car that recorded it |
| *the stack exited* | read `tmp/map-replay-launch.log`, which the message names |
| The report: *the bag has no ... nearest_voxel_transformation_likelihood* | NDT never ran: the initial pose was refused or never set. See `tmp/map-replay-seed.log` |
| The scan sits beside the walls from the first second | the car does not start at the map origin facing +x; pass `SEED_POSE` |
| No node starts on a workstation; DDS buffer errors | the workspace's CycloneDDS profile asks for 10 MB socket buffers: `sudo sysctl -w net.core.rmem_max=10485760` |
| Packages not found, or nodes run but every topic is empty | the terminal is not in the clone's root, `.envrc` is not allowed (`direnv allow`), or the clone is not built |
