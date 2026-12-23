# Recommended Installation

This guide installs AutoSDV with the automated setup program. Make sure you have
[prepared your operating system](./overview.md#operating-system-preparation) first.

## Repository Clone

The workspace is mostly submodules, so clone recursively:

```bash
cd ~
git clone --recursive https://github.com/NEWSLabNTU/AutoSDV.git
cd AutoSDV
```

If you already cloned without `--recursive`:

```bash
just checkout    # git submodule update --init --recursive --checkout
```

## Setup Program

```bash
./setup.sh
```

Pick a profile, confirm, and let it run. Nothing is installed until you confirm.

| Profile | For |
|---------|-----|
| `dev` | a development workstation: everything needed to build, simulate and run |
| `vehicle` | a vehicle computer: `dev`, plus the u-blox GNSS udev rules |
| `ci` | build-only automation. **No Autoware**, so not what you want on a laptop |

Unattended, same thing:

```bash
./setup.sh --run --profile dev --yes
```

The menu lists every step with a one-line reason, so read it there rather than
here. Two of them ask you to choose, and both have a sensible default:

- **TensorRT engines**: download the set published for this machine (about 30
  seconds) or build them here (about an hour on an Orin). The download is the
  default; it falls back to building when nothing matches your hardware.
- **ZED SDK**: checked, not installed, because Stereolabs ships no apt package.
  If you have a ZED camera the run ends by telling you what to download; see
  [ZED SDK Installation](./zed-sdk.md). Without a camera, ignore it.

## Build

The workspace is built with colcon, and this is the full command:

```bash
source /opt/autoware/1.5.0/setup.bash
colcon build --base-paths src --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --cargo-args --release
```

Four flags, each load-bearing:

| flag | what it does |
|------|--------------|
| `--base-paths src` | build the packages under `src/`, not whatever else is in the directory |
| `--symlink-install` | install by symlink, so edits to YAML, XML and Python take effect without rebuilding |
| `--cmake-args -DCMAKE_BUILD_TYPE=Release` | optimised C++ |
| `--cargo-args --release` | optimised Rust; `CMAKE_BUILD_TYPE` does not reach cargo, and an unoptimised `cuda_ndt_matcher` runs roughly 15x slower |

**Shortcut:** `just build` runs exactly that, sourcing included.

```bash
just build
```

Expect a few minutes and a `Summary:` line with no failed packages; warnings on
stderr are normal.

## Installation Check

```bash
./setup.sh --status
```

Then [Verifying the Installation](./verify.md), a handful of checks that take a
minute.

## Next

[The tutorial](../../tutorial/00-what-you-will-build.md): drive in simulation,
twice, and see the system actually run. That is the real proof the install
worked.

---

## Optional Setup

Nothing below is needed for a working install.

### Automatic Environment with direnv

AutoSDV ships an `.envrc` that activates the environment when you enter the
directory:

```bash
sudo apt install direnv
echo 'eval "$(direnv hook bash)"' >> ~/.bashrc   # or your shell's equivalent
source ~/.bashrc

cd ~/AutoSDV
direnv allow
```

Without direnv, source two lines by hand in each new shell:

```bash
source /opt/autoware/1.5.0/setup.bash   # includes ROS 2
source install/setup.bash               # after the first build
```

Those two lines are where package dependencies are resolved; see
[Environment Setup](../../concepts/environment.md).

### [`setup.sh`]([[ autosdv_src ]]/setup.sh) on the Command Line

```bash
./setup.sh --status                      # what is installed, checked against the machine
./setup.sh --list                        # every step, and whether it applies here
./setup.sh --run --profile dev --yes     # unattended
./setup.sh --rerun opencv                # one step again
./setup.sh --run --dry-run --profile ci  # print what would run, install nothing
./setup.sh --plain                       # numbered menu, when curses cannot drive the terminal
```

`--status` is not a log of what you ran. Where a step can be checked on the
machine, **the machine's answer wins**, so a step can read as not installed
although you installed it, and be right: a reboot drops the loopback
`MULTICAST` flag, a JetPack OTA replaces the OpenCV headers, an Autoware upgrade
invalidates the mirrored model tree.

### TensorRT Engines

If you skipped the engine step, or want to change your mind:

```bash
just engines          # the published set for this machine, else build
just build-engines    # build here, ignoring what is published
```

Safe to re-run: a second run notices the cache is in place and does nothing, and
an interrupted download resumes.

Engines are tied to the GPU *and* the TensorRT version, so they cannot be baked
into an image built elsewhere, and must be redone after an Autoware or JetPack
upgrade.

## Troubleshooting

### Build Failure on a Missing Package

Usually rosdep has not resolved something:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### Missing `cuda_ndt_matcher` after a Successful Build

The Rust toolchain or `colcon-cargo-ros2` is missing, and colcon skipped the
package without saying so:

```bash
./setup.sh --rerun rust
./setup.sh --rerun colcon-cargo-ros2
just build
```

### ROS 2 Node Startup Failure

Kernel socket buffers. This is not subtle, because nothing starts:

```bash
./setup.sh --rerun cyclonedds-sysctl
```

### Node Discovery Failure after a Reboot

The loopback interface lost its `MULTICAST` flag:

```bash
./setup.sh --status          # multicast-lo will report as not satisfied
./setup.sh --rerun multicast-lo
```

### Perception Model Recompilation on Every Launch

The writable data tree step was skipped, or an Autoware upgrade invalidated the
mirror:

```bash
just setup-autoware-data
```

### CUDA or TensorRT Problems

Check what your Autoware installation actually requires, rather than what you
think you installed:

```bash
ldd /opt/autoware/1.5.0/lib/libtensorrt_ops.so | grep nvinfer
# libnvinfer.so.10  -> you need TensorRT 10.x, not 8.x
nvidia-smi
```

### Installed Step Reported as Not Installed

That is `--status` reading the machine rather than its own records, and it is
usually right.

## Getting Help

- [AutoSDV GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
