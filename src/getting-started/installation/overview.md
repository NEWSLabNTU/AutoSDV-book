# Software Installation

## Differences from an Autoware Installation

Autoware's own documentation has you clone a workspace, `vcs import` dozens of
repositories and spend an hour or more in `colcon build`. **AutoSDV does not.**
Autoware arrives as **Debian packages** in `/opt/autoware/1.5.0`, the version
pinned in [`versions.yaml`]([[ autosdv_src ]]/versions.yaml), so nothing of Autoware is compiled on your
machine; a source build costs hours on an Orin. **AutoSDV itself is still
compiled**: `src/` is a colcon workspace that `just build` builds.

The result is a binary Autoware underneath and a source workspace on top, joined
by the two `source` lines in [Environment Setup](../../concepts/environment.md).
Read that page if anything later says "package not found".

## Target Machines

| Machine | Use | Method |
|---|---|---|
| Ubuntu 22.04 laptop or desktop; GPU optional, 20 GB free ([Machine Requirements](../requirements.md)) | simulations and development | [Recommended Installation](./recommended.md) |
| NVIDIA Jetson AGX Orin 64GB ([Vehicle Assembly](../hardware-assembly.md)) | the vehicle | [Recommended Installation](./recommended.md) |
| any laptop: Windows, macOS (including Apple Silicon) or Linux | the simulations only, nothing installed on the host | [Desktop Container](../../running/container.md) |

If you only want to run the simulations (a workshop, a demonstration, a first look), the
[Desktop Container](../../running/container.md) needs one command and no ROS 2,
Autoware or build; you can skip the rest of this page.
[Manual Environment Setup](./manual-environment.md) is for advanced users who
need a custom configuration.

## Operating System Preparation

### NVIDIA Jetson AGX Orin

1. Download and install [NVIDIA SDK Manager](https://developer.nvidia.com/sdk-manager)
2. Flash the Jetson with:
   - **JetPack SDK 6.2.2 or newer** (a floor, not an exact version)
   - all CUDA and TensorRT packages selected
   - an external NVMe SSD as the target, not the internal eMMC

**Check the L4T version, not the JetPack version,** once the board is up:

```bash
head -1 /etc/nv_tegra_release     # "# R36 (release), REVISION: 5.0" -> L4T 36.5.0
```

JetPack's patch numbering crosses an L4T *minor* inside the 6.2 series
([NVIDIA's mapping](https://developer.nvidia.com/embedded/jetpack-archive)):

| JetPack | L4T | |
|---------|-----|---|
| 6.2 | 36.4.3 | below the floor |
| 6.2.1 | 36.4.4 | below the floor |
| **6.2.2** | **36.5.0** | the floor |
| 6.2.3 | 36.5.2 | fine |

Three things follow the L4T number: the [ZED SDK installer](./zed-sdk.md) is
published per L4T minor, NVIDIA's Jetson apt pocket is `r36.5`, and prebuilt
TensorRT engine sets are keyed by L4T. A board at the floor misses the set
published from JetPack 6.2.1 and builds its own the first time, in about an hour
([TensorRT Engines](./recommended.md#tensorrt-engines)). The arm64 Autoware
package's suffix `jetpack62` names the 6.2 series, which includes 6.2.2.

### Ubuntu 22.04 PC

1. Install Ubuntu 22.04 LTS
2. Install the NVIDIA driver (version 550 or higher):
   ```bash
   sudo apt update
   sudo apt install nvidia-driver-550
   ```
3. Install **CUDA 12.x** using the deb (network) installer
4. Install **TensorRT 10.x**

!!! warning "TensorRT must be 10.x, not 8.x"

    Autoware 1.5.0 is linked against `libnvinfer.so.10`. With TensorRT 8.6
    (`libnvinfer.so.8`), perception fails to load with an error that names a
    shared object rather than the real cause. To see what your installation
    requires:

    ```bash
    ldd /opt/autoware/1.5.0/lib/libtensorrt_ops.so | grep nvinfer
    # libnvinfer.so.10 => ...
    ```

    and the CUDA major version:

    ```bash
    ldd /opt/autoware/1.5.0/lib/libautoware_lidar_centerpoint_cuda_lib.so \
      | grep -E 'cublas|cudart'
    # libcublas.so.12 => ...
    ```

    Any CUDA 12.x and TensorRT 10.x that provide these sonames work; the patch
    versions do not matter.

## ZED SDK Installation (ZED Cameras Only)

With a ZED camera, install the ZED SDK by hand before continuing; the setup
script does not install it. See [ZED SDK Installation](./zed-sdk.md).

## Next Step

[Recommended Installation](./recommended.md).
