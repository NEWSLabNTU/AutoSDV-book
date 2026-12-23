# COSS Park Scenario

The localization stack replayed against a recorded drive from one command, with a metrics
report and no vehicle. The recording is the
[COSS Park test bag](datasets.md#coss-park-test-bag); the map is
[`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning). To run the replay by
hand, follow [Logging Simulation](../tutorial/03-logging-simulation.md).

## Usage

```bash
just demo check        # are the prerequisites in place?
just demo run          # everything
just demo stop         # stop the stack it leaves running
```

`just demo run` fetches the rosbag if it is missing, launches
`logging_simulator.launch.yaml` with `pose_source:=cuda_ndt` and `use_gnss:=false`, waits
for the map to load, scales the recorded wheel speed by 0.5, and replays the bag,
publishing the initial pose 8 s into it. It records the localization topics to
`tmp/demo-runs/<label>_<stamp>/bag`, prints the metrics and **leaves the stack running**
for inspection.

!!! warning "`just demo run` and `just demo stop` stop more than the demo"

    Both kill every `component_container` and `rviz2` process on the machine. Do not run
    them beside another ROS 2 system.

## Variants

| Recipe | Difference |
|---|---|
| `just demo run-headless` | no RViz, and the stack is stopped at the end |
| `just demo run-manual-init` | no initial pose: set it yourself in RViz |
| `just demo run-raw-speed` | the recorded wheel speed without the scaler: the pose lurches |

Environment variables of `just demo run`:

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

The input is fixed, so `compare` on runs before and after a change shows its effect.
Metrics: [Results Report](../tutorial/03-logging-simulation.md#results-report).
Interpreting them: [Localization Diagnostics](../guides/localization-diagnostics.md).

## Matcher Benchmarks

```bash
just demo bench                 # cuda_ndt on GPU, the same code on CPU, and Autoware's
just demo bench-offline         # GPU versus CPU on identical recorded input
just demo bench-nvtl-probe      # NVTL scoring parity between the two, at identical poses
just demo bench-report <tsv>    # rebuild a report from runs already recorded
```

Compare speeds with `bench-offline`: live runs see different scans.
