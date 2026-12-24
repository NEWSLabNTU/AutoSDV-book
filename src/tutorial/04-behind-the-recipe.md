# 4. Launch Layers

`just demo run` showed you none of what it did. This page opens it one layer at a time,
because when something fails you will need to run the layer underneath the one that
broke:

1. **A recipe**: `just demo run`, which calls
2. **a launch runner**: `play_launch launch …` or `ros2 launch …`, either one, with
   the same arguments, inside
3. **the environment everything needs**: `source …/setup.bash`.

## Layer 3: Environment

At the bottom, always, two lines:

```bash
source /opt/autoware/1.5.0/setup.bash   # ROS 2 Humble AND Autoware
source install/setup.bash               # the AutoSDV workspace
```

`just` recipes source these internally, so they work in a terminal where `ros2` is not
on the `PATH`, and a hand-run command in the same terminal does not. "command not
found" or "package not found" means this layer; see
[Environment Setup](../concepts/environment.md).

## Layer 2: Launch Runner

A launch runner reads a launch file and starts its nodes. The two are interchangeable:
`play_launch` replaces `ros2 launch`, it does not run on top of it. Both take the
installed package, the launch file inside it, then `name:=value` arguments (see
[Launch Files](../concepts/launch-files.md)):

```bash
play_launch launch autosdv_launch logging_simulator.launch.yaml   # this book's choice
ros2 launch        autosdv_launch logging_simulator.launch.yaml   # the reference runner
```

### `play_launch`

It shuts the whole stack down cleanly, and adds a web UI at `http://127.0.0.1:8080`,
per-process CPU/memory/GPU monitoring and `/diagnostics` collection. It is **our own
software**; [chapter 6](./06-play-launch.md) covers when it can differ from
`ros2 launch`.

It can also resolve a launch without running it:

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=sim pose_source:=mcl -o ./tmp/resolved.yaml
```

This writes every node the launch *would* start with every parameter it *would* get.
When an argument seems to have no effect, it shows whether it reached a node.
`vehicle_id:=sim` names the simulated nominal car, which exists on every machine; on a
real car you pass your own instance
([tutorial 8](08-bring-up-sensors.md#step-2-per-car-sensor-configuration)).

### `ros2 launch`

The reference implementation, to switch to when you suspect `play_launch`. AutoSDV runs
most nodes as **composable nodes** inside container processes, and killing
`ros2 launch` by PID leaves the containers running, holding memory and the GPU. Kill
the **process group** instead:

```bash
ros2 launch autosdv_launch logging_simulator.launch.yaml &
LAUNCH_PID=$!
# ... testing ...
kill -- -$(ps -o pgid= -p $LAUNCH_PID | tr -d ' ')
```

and check afterwards:

```bash
ros2 node list    # should be empty
```

## Layer 1: `just` Recipe

```bash
just demo run
```

The recipe is [`demo/justfile`]([[ autosdv_src ]]/demo/justfile), which calls
[`demo/scripts/run-coss-ndt.sh`]([[ autosdv_src ]]/demo/scripts/run-coss-ndt.sh). Its
core is:

```bash
play_launch launch --web-addr 0.0.0.0:8081 \
    autosdv_launch logging_simulator.launch.yaml \
    pose_source:=$POSE_SOURCE \
    map_path:=$MAP \
    use_gnss:=false \
    rviz:=$RVIZ
```

Around it runs the orchestration listed in [chapter 1](./01-first-run.md#running-the-demo).
Two steps make the result reproducible, and are what people get wrong by hand: it
waits for `ndt_scan_matcher` to *exist* rather than for a guessed number of seconds,
and it seeds a known pose 8 s into playback.

### Manual Reproduction

```bash
# terminal 1
source /opt/autoware/1.5.0/setup.bash && source install/setup.bash
play_launch launch autosdv_launch logging_simulator.launch.yaml \
  pose_source:=cuda_ndt use_gnss:=false

# terminal 2: after the map has loaded
source /opt/autoware/1.5.0/setup.bash && source install/setup.bash
ros2 bag play data/rosbags/outdoor_20251226_153115 --clock

# terminal 3: seed the pose, or click 2D Pose Estimate in RViz
python3 demo/scripts/seed_initialpose.py
```

The same system, without the waiting, the recording and the metrics.

## `just` Recipe Reference

| Recipe | Wraps |
|---|---|
| `just build` | `colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --cargo-args --release` |
| `just launch` | `play_launch launch --web-addr 0.0.0.0:8081 autosdv_launch autosdv.launch.yaml` (plus `rviz:=false` with no `$DISPLAY`) |
| `just coss logging-sim` | the same, with `logging_simulator.launch.yaml`, the COSS map, and the two arguments that need no GPU |
| `just coss planning-sim` | `play_launch launch autosdv_launch planning_simulator.launch.xml` with the COSS map and AutoSDV's vehicle and sensor models |
| `just demo stop` | kills the stack's process group |

Note that `just launch` moves the web UI to **8081**, not `play_launch`'s 8080, and
silently disables RViz when `$DISPLAY` is unset. Arguments to a recipe go in one
quoted string, which `just` requires:

```bash
just launch "vehicle_id:=my_car pose_source:=ndt launch_perception:=false"
```

## Layer Choice

- **Daily work**: the `just` recipes, which are shorter and carry flags that matter.
- **Anything unusual** (a new argument combination, another launch file, debugging):
  `play_launch launch` directly.
- **When you suspect `play_launch` itself**: the same command with `ros2 launch`.
  See [chapter 6](./06-play-launch.md).

**Next:** [5. Map and Rosbag Data](./05-map-and-rosbag.md), what the data you have
been replaying is.
