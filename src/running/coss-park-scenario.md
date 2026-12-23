# COSS Park Scenario

The localization stack replayed against a recorded drive, from one command, with a metrics
report at the end. It needs no vehicle. The recording is the
[COSS Park test bag](datasets.md#coss-park-test-bag); the map is
[`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning), in the repository.

To run the same replay by hand and learn what it shows, follow
[Logging Simulation](../tutorial/03-logging-simulation.md).

## Usage

```bash
just demo check        # are the prerequisites in place?
just demo run          # everything
just demo stop         # stop the stack it leaves running
```

`just demo run` does the following, in order:

1. fetches the rosbag if it is missing
2. stops any logging simulation left from an earlier run
3. launches `logging_simulator.launch.yaml` with `pose_source:=cuda_ndt`,
   `use_gnss:=false`, and RViz when `$DISPLAY` is set
4. waits until the matcher has loaded the 4.9 M-point map, up to 240 s
5. starts the wheel speed scaler (factor 0.5) and remaps the bag's velocity topic
   through it
6. records the localization, vehicle status, diagnostics and TF topics to
   `tmp/demo-runs/<label>_<stamp>/bag`
7. replays the bag, and publishes the initial pose 8 s into it
8. prints the metrics and **leaves the stack running** for inspection

!!! warning "`just demo run` and `just demo stop` stop more than the demo"

    Both kill every `component_container` and `rviz2` process on the machine, not only
    those of the demo. Do not run them beside another ROS 2 system.

## Variants

| Recipe | Difference |
|---|---|
| `just demo run-headless` | no RViz, and the stack is stopped at the end |
| `just demo run-manual-init` | no initial pose: set it yourself in RViz |
| `just demo run-raw-speed` | the recorded wheel speed without the scaler: the pose lurches |

Each takes an optional label for its run directory. These environment variables change
`just demo run`:

| Variable | Default | Meaning |
|---|---|---|
| `POSE_SOURCE` | `cuda_ndt` | `ndt` runs Autoware's CPU matcher |
| `NDT_USE_GPU` | `1` | `0` runs `cuda_ndt`'s own CPU path |
| `RATE` | `1.0` | playback rate |
| `KEEP_UP` | `true` | `false` stops the stack at the end |

## Results

```bash
just demo report                      # metrics of the most recent run
just demo report <run_dir>            # of a specific run
just demo list-runs
just demo compare a=<dir> b=<dir>     # runs side by side
just demo map-quality                 # does the map cover the scan, and agree with it?
just demo yaw-bias                    # heading versus direction of travel
just demo clean                       # delete the runs (several GB each)
```

The input is a fixed recording, so `compare` on a run before and after a change shows the
effect of the change. What each metric means is in
[Results Report](../tutorial/03-logging-simulation.md#results-report).

## Matcher Benchmarks

```bash
just demo bench                 # cuda_ndt on GPU, the same code on CPU, and Autoware's
just demo bench-offline         # GPU versus CPU on identical recorded input
just demo bench-nvtl-probe      # NVTL scoring parity between the two, at identical poses
just demo bench-report <tsv>    # rebuild a report from runs already recorded
```

Use `bench-offline` to compare speeds: both sides get identical input, while live runs see
different scans.

## Related

- [Datasets and Rosbags](./datasets.md)
- [Localization Diagnostics](../guides/localization-diagnostics.md)
- [Command Reference](../reference/commands.md#demo-end-to-end-scenarios)
