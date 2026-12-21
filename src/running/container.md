# Desktop Container

A Docker image with ROS 2, Autoware and AutoSDV's prerequisites, and a desktop with RViz
that you open in a browser. It runs on Windows, Linux and macOS (Intel and Apple Silicon).
It is not the unmaintained [`docker/` image](../getting-started/installation/docker.md).

## Images

| Image | Contents |
|---|---|
| `jerry73204/autosdv:desktop` *(launcher default)* | every prerequisite, **no AutoSDV build**. Your checkout is mounted at `/workspace`, and you build it there |
| `jerry73204/autosdv:sim` | the same with a workspace already built at `/opt/AutoSDV`: simulations run without a build. Frozen in September 2026 |

`:desktop` is a multi-architecture tag: Docker pulls the amd64 image on Windows, Linux and
Intel Macs, and the arm64 image on Apple Silicon.

## Requirements

| | |
|---|---|
| **Docker Desktop** (or Docker Engine on Linux) | [docs.docker.com/desktop](https://docs.docker.com/desktop/) |
| **Disk** | 30 GB free |
| **Memory given to Docker** | 8 GB minimum, **12 GB recommended**; see [Docker Memory](#docker-memory) |
| **Download** | 5.4 GB on Apple Silicon, 14.3 GB elsewhere (measured on `:sim`) |

No GPU is needed. On macOS none is possible: the hypervisor exposes no GPU to a container.

## Container Start

The map is in the repository, not in the image, so clone it first, then run the launcher:

=== "Linux / macOS"

    ```bash
    git clone https://github.com/NEWSLabNTU/AutoSDV.git
    cd AutoSDV
    ./docker/desktop/autosdv.sh                                       # :desktop
    ./docker/desktop/autosdv.sh --image jerry73204/autosdv:sim        # or :sim
    ```

=== "Windows (PowerShell)"

    ```powershell
    git clone https://github.com/NEWSLabNTU/AutoSDV.git
    cd AutoSDV
    .\docker\desktop\autosdv.ps1                                      # :desktop
    .\docker\desktop\autosdv.ps1 -Image jerry73204/autosdv:sim        # or :sim
    ```

    If PowerShell answers *"running scripts is disabled"*, allow local scripts for your
    account, once:

    ```powershell
    Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
    ```

The first run pulls the image, starts the container and opens a shell in it with ROS 2 and
Autoware sourced. The desktop is at:

```
http://localhost:6080/vnc.html?autoconnect=1&resize=remote
```

Run the launcher again for a **second shell in the same container**; the logging
simulation needs two. The container keeps running when a shell closes.

### Mounts

| In the container | On the host | Used by |
|---|---|---|
| `/workspace` | the repository, or `--workspace DIR` | your work. The only place whose contents survive removing the container |
| `/opt/AutoSDV/data` | the repository's `data/` | `:sim`, for its map and rosbags |

Mounts, image and GPU access are fixed when the container is created. To change one, stop
the container and start it again.

### Launcher Options

| | Linux / macOS | Windows | Environment variable |
|---|---|---|---|
| another image | `--image IMAGE` | `-Image IMAGE` | `AUTOSDV_IMAGE` |
| another directory at `/workspace` | `--workspace DIR` | `-Workspace DIR` | `AUTOSDV_WORKSPACE` |
| newer image first | `--pull` | `-Pull` | |
| pass an NVIDIA GPU through | `--gpu` | `-Gpu` | |
| stop and remove the container | `--stop` | `-Stop` | |
| another browser port than 6080 | | | `AUTOSDV_PORT` |
| another container name than `autosdv` | | | `AUTOSDV_CONTAINER` |

`--gpu` needs the NVIDIA Container Toolkit on Linux and an NVIDIA driver of at least
570.124.06. On Windows it goes through Docker Desktop's WSL2 GPU support.

## Simulations

In `:desktop`, build your checkout once, in `/workspace`:

```bash
just build
```

Then, in either image, run the simulations of [First Run](../tutorial/01-first-run.md).
RViz stays black for about 90 seconds while the map loads.

When you call `play_launch` yourself, add `--container-mode observable`. The default
(`isolated`) starts one process per composable node, which can exhaust Docker's memory.
Measured on the logging simulation:

| `--container-mode` | processes | memory |
|---|---|---|
| `isolated` (default) | 126 | 4.56 GiB |
| `observable` | 49 | 2.05 GiB |

[play_launch](../tutorial/06-play-launch.md#container-mode) describes the modes.

## Docker Memory

Set it in **Docker Desktop, Settings, Resources, Memory**: 12 GB if the machine can spare
it, 8 GB at least. Docker Engine on Linux has no such limit.

With too little memory, unrelated nodes crash as they start, and nothing mentions memory:

```
Composable node '/map/lanelet2_map_visualization' crashed: killed by signal 6 (Aborted)
Composable node '/adapi/node/vehicle_metrics' crashed: killed by signal 6 (Aborted)
```

Raise the memory and use `--container-mode observable` before looking for a bug.

## Offline Distribution

To install on many machines, export the images once and serve them on the local network:

```bash
OUT_DIR=/srv/autosdv ./docker/desktop/export-images.sh          # both architectures
./docker/desktop/serve-images.sh /srv/autosdv                   # prints the address
```

`AUTOSDV_IMAGE` or `AUTOSDV_VARIANT` selects another image. The export also holds the
COSS Park recording (`ROSBAG=0` leaves it out) and a `READ-ME-FIRST.txt`. Each user
downloads the file for their machine and loads it; the launcher then pulls nothing:

| Machine | File |
|---|---|
| Windows, Linux, Intel Mac | `AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz` |
| Apple Silicon Mac | `AutoSDV-for-Apple-Silicon-Mac.tar.gz` |

```bash
docker load -i AutoSDV-for-Apple-Silicon-Mac.tar.gz
```

## Limitations

- **The vehicle.** Run AutoSDV on a car from a
  [native installation](../getting-started/installation/overview.md).
- **`pose_source:=cuda_ndt`** needs an NVIDIA GPU. Without one, use `pose_source:=ndt`.
- **Perception** needs a GPU and TensorRT engines, which the image does not contain. Use
  `launch_perception:=false`.
- **A missing map crashes the map loader.** `lanelet2_map_loader` ends with `killed by
  signal 11` when `map_path` holds no map; in `:sim`, check the `data` mount.
