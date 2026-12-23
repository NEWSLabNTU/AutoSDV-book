# 6. play_launch

Every launch command in this book has been `play_launch launch`. This page says what it
is, why it is used, and, because **it is our own software**, how to step around it when
something goes wrong.

## Overview

A launch runner that replaces `ros2 launch`, with the same positions and arguments:

```bash
play_launch launch <package> <launch_file> [name:=value ...]
```

The setup program installs it; otherwise install it from PyPI:

```bash
pip install play_launch
play_launch setcap      # optional: per-process I/O monitoring, non-root RT scheduling
```

## Motivation

- **It shuts the system down properly**, the main reason. Killing `ros2 launch` leaves
  the container processes running; `play_launch` escalates SIGINT → SIGTERM → SIGKILL
  across the whole process group.
- **A web UI**, by default at `http://127.0.0.1:8080`, listing every node's state and
  streaming its logs.
- **Monitoring**: per-process CPU, memory, I/O and GPU, plus `/diagnostics`.
- **A resolve/replay workflow:**

```bash
play_launch resolve <pkg> <file> args…        # what would start, without starting it
play_launch dump launch <pkg> <file> args…    # write a resolved system model
play_launch up system_model.yaml              # spawn from that model, repeatedly
```

`resolve` answers "did my argument take effect" without launching anything.

## Relation to `ros2 launch`

Every launch file in the ecosystem is written and tested against `ros2 launch`.
`play_launch` is maintained by this project, so when a launch file misbehaves under it,
first ask **is this us?** Two options mark where it can differ.

### Parser

`play_launch` reimplements the launch-file language in Rust, and ships the original
Python implementation as a fallback:

```bash
play_launch launch <pkg> <file> --parser python
```

The reimplementation can disagree with the reference on unusual files. If a launch
file fails to parse, or parses into something unexpected, try this first.

### Container Mode

By default `play_launch` overrides how composable nodes are containerised, to isolate
processes:

```bash
play_launch launch <pkg> <file> --container-mode isolated     # default: fork+exec per node
play_launch launch <pkg> <file> --container-mode observable   # shared process, ComponentEvents
play_launch launch <pkg> <file> --container-mode stock        # no override at all
```

`stock` uses the container the launch file asked for. Try it when a composable node
will not load, or works under `ros2 launch` and not here.

## Fallback Ladder

In order; each step gives up one of `play_launch`'s behaviours:

```bash
play_launch launch <pkg> <file> …                        # 1. default
play_launch launch <pkg> <file> --parser python          # 2. if it parses wrong
play_launch launch <pkg> <file> --container-mode stock    # 3. if composable nodes misbehave
ros2 launch <pkg> <file> …                                # 4. the reference; always available
```

At step 4 you have also given up the shutdown handling, so kill by process group:

```bash
kill -- -$(ps -o pgid= -p <pid> | tr -d ' ')
ros2 node list    # confirm it is empty
```

## Fault Isolation

> **If it works under `ros2 launch` and not under `play_launch`, that is a
> `play_launch` bug.**

Report it to [play_launch](https://github.com/NEWSLabNTU/play_launch), not as an
AutoSDV issue, with the launch file, the arguments, and the rung of the ladder that
made it work. If it fails under both, the launch file or configuration is at fault.

## Web UI Ports

| Started with | Web UI |
|---|---|
| `play_launch launch …` | `http://127.0.0.1:8080` |
| `just launch`, `just sim …`, `just demo run` | `http://localhost:8081` |

The `just` recipes pass `--web-addr 0.0.0.0:8081`. The wrong port shows nothing, which
looks like a system that failed to start. `0.0.0.0` also makes the UI reachable from
other machines on your network.

## Upgrades

`play_launch` has had breaking changes (`replay` became `up` in 0.9.0, among others),
some of which change behaviour rather than erroring. The setup program installs a
version known to work with this repository; if you upgrade it yourself and launches
behave oddly, suspect the upgrade.

## Next Steps

- **[Localization Methods](../guides/localization-methods.md)**: what else
  `pose_source` can be
- **[Presets](../guides/presets.md)**: configuring perception and localization
- **[On the Vehicle](../running/on-the-vehicle.md)**: the full argument reference
- **[Maps](../guides/maps.md)**: building a map for your own site

**Next:** [7. ROS 2 Nodes, Topics and Launch](./07-ros2-instrumenting-a-drive.md)
