# Recommended Installation

First [prepare your operating system](./overview.md#operating-system-preparation).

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

Pick a profile and confirm; nothing is installed before that.

| Profile | For |
|---------|-----|
| `dev` | a development workstation: everything needed to build, simulate and run |
| `vehicle` | a vehicle computer: `dev`, plus the u-blox GNSS udev rules |
| `ci` | build-only automation. **No Autoware**, so not what you want on a laptop |

Unattended:

```bash
./setup.sh --run --profile dev --yes
```

The menu explains each step in one line. Two steps ask you to choose:

- **TensorRT engines**: download the set published for this machine (about 30
  seconds, the default) or build them here (about an hour on an Orin). With no
  match for your hardware it builds.
- **ZED SDK**: checked, not installed, since Stereolabs ships no apt package.
  With a ZED camera, the run ends by naming the download; see
  [ZED SDK Installation](./zed-sdk.md). Without one, ignore it.

## Build

The full colcon command:

```bash
source /opt/autoware/1.5.0/setup.bash
colcon build --base-paths src --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --cargo-args --release
```

| flag | what it does |
|------|--------------|
| `--base-paths src` | build only the packages under `src/` |
| `--symlink-install` | install by symlink, so edits to YAML, XML and Python take effect without rebuilding |
| `--cmake-args -DCMAKE_BUILD_TYPE=Release` | optimised C++ |
| `--cargo-args --release` | optimised Rust; `CMAKE_BUILD_TYPE` does not reach cargo, and an unoptimised `cuda_ndt_matcher` runs roughly 15x slower |

`just build` runs exactly that, sourcing included:

```bash
just build
```

Expect a few minutes and a `Summary:` line with no failed packages; warnings on
stderr are normal.

## Next

[Verifying the Installation](./verify.md) (a minute of checks), then
[the tutorial](../../tutorial/00-what-you-will-build.md), whose simulations are
the real proof the install worked.

---

## Optional Setup

### Automatic Environment with direnv

AutoSDV's `.envrc` activates the environment when you enter the directory:

```bash
sudo apt install direnv
echo 'eval "$(direnv hook bash)"' >> ~/.bashrc   # or your shell's equivalent
source ~/.bashrc

cd ~/AutoSDV
direnv allow
```

Without direnv, source these in each new shell
([Environment Setup](../../concepts/environment.md) explains them):

```bash
source /opt/autoware/1.5.0/setup.bash   # includes ROS 2
source install/setup.bash               # after the first build
```

### [`setup.sh`]([[ autosdv_src ]]/setup.sh) on the Command Line

```bash
./setup.sh --status                      # what is installed, checked against the machine
./setup.sh --list                        # every step, and whether it applies here
./setup.sh --rerun opencv                # one step again
./setup.sh --run --dry-run --profile ci  # print what would run, install nothing
./setup.sh --plain                       # numbered menu, when curses cannot drive the terminal
```

`--status` checks the machine where it can, and **the machine's answer wins**
over its own records. A step you installed can therefore read as not installed,
correctly: a reboot drops the loopback `MULTICAST` flag, a JetPack OTA replaces
the OpenCV headers, an Autoware upgrade invalidates the mirrored model tree.

### TensorRT Engines

If you skipped the engine step:

```bash
just engines          # the published set for this machine, else build
just build-engines    # build here, ignoring what is published
```

Both are safe to re-run, and an interrupted download resumes. Engines are tied
to the GPU *and* the TensorRT version: they cannot come from an image built
elsewhere, and must be redone after an Autoware or JetPack upgrade.

## Troubleshooting

### Build Failure on a Missing Package

Usually an unresolved rosdep dependency:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### Missing `cuda_ndt_matcher` after a Successful Build

The Rust toolchain or `colcon-cargo-ros2` is missing, and colcon skipped the
package silently:

```bash
./setup.sh --rerun rust
./setup.sh --rerun colcon-cargo-ros2
just build
```

### ROS 2 Node Startup Failure

If nothing starts, the kernel socket buffers are too small:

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

The writable data tree is missing or outdated after an Autoware upgrade:

```bash
just setup-autoware-data
```

### CUDA or TensorRT Problems

Check what your Autoware actually requires:

```bash
ldd /opt/autoware/1.5.0/lib/libtensorrt_ops.so | grep nvinfer
# libnvinfer.so.10  -> you need TensorRT 10.x, not 8.x
nvidia-smi
```

## Getting Help

- [AutoSDV GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
