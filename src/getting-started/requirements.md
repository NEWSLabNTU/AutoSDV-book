# Machine Requirements

Read this before installing on your own laptop or desktop. Both simulations run
on four cores, 8 GB and no GPU, so the machine you already have probably
suffices. The figures were measured on one desktop: treat them as a floor, not a
guarantee.

This page is not about the vehicle's computer, a Jetson AGX Orin whose load is
dominated by sensor traffic; see [Vehicle Assembly](./hardware-assembly.md).

## Summary

| | Minimum | Comfortable |
|---|---|---|
| OS | **Ubuntu 22.04 LTS** (not negotiable, see below) | Ubuntu 22.04 LTS |
| CPU | 4 cores | 8 cores or more |
| RAM | 8 GB | 16 GB |
| Free disk | 20 GB | 40 GB |
| GPU | **none** | NVIDIA, CUDA 12.x |

The minimum runs both simulations and builds the workspace; "comfortable" also
leaves room for the GPU path and perception.

### Ubuntu 22.04 Requirement

AutoSDV is built on ROS 2 Humble, which is not packaged for 24.04: not a newer
Ubuntu, not Debian, not WSL as a first choice. A virtual machine with enough
cores and RAM runs the simulations, but without the GPU.

## Disk

About **11 GB** all told: Autoware 4.8 GB, the repository ~1 GB, the built
workspace ~1 GB, and a 2.8 GB rosbag that only the logging simulation needs.

Keep **20 GB** free, since the rosbag's download and unpacked copy coexist for a
while and logs accumulate under `play_log/`; 40 GB if you record your own bags.
The map, [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning), is in the repository; the rosbag
is the only large fetch ([Datasets and Rosbags](../running/datasets.md)).

## GPU

**Neither simulation requires one.** The planning simulation never touches a
GPU; the logging simulation keeps up with the recording on the CPU with
`pose_source:=ndt launch_perception:=false`. A GPU buys two things:

| | Needs | Costs |
|---|---|---|
| `pose_source:=cuda_ndt` | CUDA, and a toolkit that knows your GPU | ~1 GiB VRAM |
| Perception (TensorRT models) | NVIDIA GPU | VRAM, plus a **10-30 minute** engine build on first launch |

The engine build is once per machine and Autoware version; `just build-engines`
runs it ahead of your first launch. Until then, use `launch_perception:=false`.

### Very New GPUs

`cuda_ndt` compiles its kernels at run time, so the CUDA toolkit must know your
card's architecture. With a card newer than the toolkit, the launcher reports
every node ready and then nothing publishes. Blackwell (RTX 50-series, sm_120)
needs **CUDA 12.8** or newer.

```bash
scripts/check-cuda-arch.sh     # also part of `just demo check`
```

If your GPU and the selected toolkit disagree, it names the installed toolkits
that would work; set `CUDA_HOME` to one before you build.

### OpenGL for RViz

RViz needs a real graphics stack: over VNC with software rendering it draws
about one frame a second. Use a local display, or VNC with GPU acceleration.

## Machine Check

```bash
just demo check
```

Reports the rosbag, the map, the build, `play_launch`, the CUDA toolkit against
your GPU, and whether a display is available, each missing item with a page that
fixes it. The measurements behind this page, including the build's memory peak
and how to cap it, are in
[`docs/reports/host-resource-measurements.md`]([[ autosdv_src ]]/docs/reports/host-resource-measurements.md).
