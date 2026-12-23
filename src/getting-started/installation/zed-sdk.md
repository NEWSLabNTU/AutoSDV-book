# ZED SDK Installation

The ZED SDK provides the drivers and APIs for ZED stereo cameras (the standard
ZED X Mini, ZED 2/2i) and ZED Link capture cards. **You install it by hand**:
Stereolabs ships only a self-extracting installer with a proprietary licence to
accept, so [`setup.sh`]([[ autosdv_src ]]/setup.sh) checks for it and tells you what to download.

Skip it if you run LiDAR only: `zed_components` then skips itself and the rest
of the workspace builds.

## Required Version

| Component | Version |
|-----------|---------|
| ZED SDK | 5.4.1 |
| ZED ROS 2 wrapper | 5.4.1 (our `ntust-workshop` branch, rebased onto `v5.4.1`) |

`zed_components` compiles against the SDK's headers, so mismatched versions fail
to build or run. The pair is recorded in [`versions.yaml`]([[ autosdv_src ]]/versions.yaml) under `zed:`; bump
both or neither.

## Prerequisites

- Ubuntu 22.04 with an NVIDIA driver and CUDA 12 (the version Autoware pins), or
- a Jetson at this project's floor, **JetPack 6.2.2 or newer**, which is L4T 36.5

## Step 1: Check

```bash
./setup.sh --run --only zed-sdk --yes
```

It prints the installed version, or else the exact download for this machine.

## Step 2: Download

| Machine | Installer |
|---------|-----------|
| amd64, Ubuntu 22.04, CUDA 12 | <https://download.stereolabs.com/zedsdk/5.4/cu12/ubuntu22> |
| Jetson, L4T 36.5 (JetPack 6.2.2+, the version this project pins) | <https://download.stereolabs.com/zedsdk/5.4/l4t36.5/jetsons> |
| Jetson, L4T 36.4 (JetPack 6.2 or 6.2.1, below the floor) | <https://download.stereolabs.com/zedsdk/5.4/l4t36.4/jetsons> |

Bookmark these stable redirects, not the versioned file they land on. On a
Jetson, choose by L4T, not JetPack (6.2.1 is L4T 36.4, 6.2.2 is L4T 36.5):

```bash
head -1 /etc/nv_tegra_release     # "# R36 (release), REVISION: 5.0" -> L4T 36.5
```

## Step 3: Installation

```bash
curl -fsSL -o zed_sdk.run 'https://download.stereolabs.com/zedsdk/5.4/cu12/ubuntu22'
chmod +x zed_sdk.run
./zed_sdk.run
```

Accept the licence, install the tools and the Python API, and allow the AI model
download if you want object detection. It takes 10-20 minutes.

## Step 4: Confirmation

```bash
./setup.sh --rerun zed-sdk     # "ZED SDK 5.4.1 is installed at /usr/local/zed."
just build                     # now builds zed_components
```

`./setup.sh --status` reads the SDK's cmake version file, as the build does, so
a wrong version reports as not installed.

## TensorRT 10.9 in the amd64 Installer

The amd64 package ships TensorRT 10.9, but Autoware's perception needs 10.8
**exactly**; otherwise it discards its cached engines and rebuilds all five
models on every launch. The `tensorrt-runtime` step installs 10.8 into a private
prefix that [`scripts/env.sh`]([[ autosdv_src ]]/scripts/env.sh) puts first for AutoSDV processes only, leaving
the system's 10.9 for the ZED SDK:

```bash
./setup.sh --run --only tensorrt-runtime --yes
```

## ZED Link Driver Installation (Optional)

For a ZED Link capture card (Mono: one camera, Dual: two, Quad: four):

1. Download the driver for your model and Ubuntu version from the
   [Stereolabs Download Center](https://www.stereolabs.com/developers/release).
2. Install it:

```bash
sudo dpkg -i zed-link-mono_*.deb    # or zed-link-dual_*.deb, zed-link-quad_*.deb
```

3. Check that the card appears as a PCIe device:

```bash
lspci | grep -i stereolabs
```

## Troubleshooting

### CUDA Not Found

```bash
nvcc --version
nvidia-smi
```

Any CUDA 12 matches Autoware's pin (`nvidia_amd64.cuda` in `versions.yaml`). It
comes from JetPack, or on a workstation from the host image or NVIDIA's apt
repository; `setup.sh` does not install one, since that would repoint
`/usr/local/cuda` for every user of the machine.

### Python Dependencies

The installer may install Python packages. numpy should resolve to
`~/.local` or `/usr/lib`, not `/usr/local`, where it can conflict:

```bash
python3 -c "import numpy; print(numpy.__file__)"
```

### Camera Not Detected

```bash
# Check USB connection
lsusb | grep -i stereo

# Add user to video group
sudo usermod -aG video $USER

# Reload udev rules
sudo udevadm control --reload-rules
sudo udevadm trigger

# Log out and back in for group changes to take effect
```

### Permission Errors

```bash
# Fix ZED SDK directory permissions
sudo chown -R root:root /usr/local/zed
sudo chmod -R 755 /usr/local/zed

# Fix calibration directory permissions
sudo chmod 777 /usr/local/zed/settings
```

## Next Step

[Recommended Installation](./recommended.md).
