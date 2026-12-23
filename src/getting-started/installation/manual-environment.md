# Manual Setup and Customization

Alternatives and additions to the automated setup, for building Autoware from
source, real-time tuning or a custom DDS configuration. **Most users should use
the [automated setup](./overview.md)** instead.

## Automated Setup Contents

What [`./setup.sh`]([[ autosdv_src ]]/setup.sh) already installs (the full list, with reasons, is
[`setup/autosdv_setup/registry.py`]([[ autosdv_src ]]/setup/autosdv_setup/registry.py), printed by `./setup.sh --list`):

- ROS 2 Humble (`ros-humble-desktop`) and the development tools (colcon, rosdep,
  vcstool)
- **Autoware 1.5.0** Debian packages, from the `autoware-localrepo` release
- The Rust toolchain and `colcon-cargo-ros2`, without which the Rust packages
  are skipped silently
- `play_launch`, the launch orchestrator
- Workspace ROS dependencies via rosdep, including the Velodyne, NMEA and serial
  drivers
- Development tools: git-lfs, pre-commit, clang-format, PlotJuggler
- Python dependencies: Adafruit-PCA9685, simple-pid
- GeographicLib and the egm2008-1 geoid
- Kernel socket buffers for CycloneDDS, and persistent multicast on loopback
- u-blox GNSS udev rules (vehicle profile only)

Opt-in, selected by no profile: the ZED SDK, the Blickfeld Scanner Library,
TensorRT engine pre-compilation, and TurboVNC/VirtualGL.

## Prerequisites

1. **Operating system prepared** (see [Target Machines](./overview.md#target-machines))
2. **ZED SDK installed** if using a ZED camera (see [ZED SDK Installation](./zed-sdk.md))

## Autoware Build from Source

To modify Autoware itself, build it from source instead of using the Debian
packages in `/opt/autoware/1.5.0`.

!!! warning "Match the pinned version exactly"

    AutoSDV's pin is in [`versions.yaml`]([[ autosdv_src ]]/versions.yaml):

    ```bash
    ./scripts/version/get-version.sh autoware.version   # 1.5.0
    ```

    `1.5.0` is a **tag** on `autowarefoundation/autoware` (and the
    `autoware_core` version its `autoware.repos` pins), not a branch:
    `-b release/1.5.0` will not resolve. To reproduce the packaged build, use
    [`NEWSLabNTU/autoware`](https://github.com/NEWSLabNTU/autoware) branch
    `1.5.0-ws`, the tag plus submodule wiring. A source build at another
    version compiles, then fails at run time on changed messages and launch
    arguments.

### Step 1: Autoware Repository Clone

```bash
mkdir -p ~/autoware_ws/src
cd ~/autoware_ws
git clone https://github.com/autowarefoundation/autoware.git -b 1.5.0
```

### Step 2: Dependency Installation

```bash
cd autoware
./setup-dev-env.sh
```

It installs CUDA, cuDNN and TensorRT (with an NVIDIA GPU), ROS 2 Humble and
Autoware's other dependencies.

### Step 3: Repository Import

```bash
mkdir -p src
vcs import src < autoware.repos
```

### Step 4: ROS Dependency Installation

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro humble
```

### Step 5: Autoware Build

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

It takes 30-60 minutes, depending on cores and whether perception is built.

### Step 6: Workspace Sourcing

```bash
echo "source ~/autoware_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

An Autoware built elsewhere works the same way: source its workspace before
building AutoSDV.

## System Optimization

For real-time performance on a deployed vehicle:

**1. CPU governor:**
```bash
sudo apt install cpufrequtils
echo 'GOVERNOR="performance"' | sudo tee /etc/default/cpufrequtils
sudo systemctl restart cpufrequtils
```

**2. System limits:**

Add to `/etc/security/limits.conf`:
```
* soft memlock unlimited
* hard memlock unlimited
* soft rtprio 99
* hard rtprio 99
```

**3. Jetson clocks and power mode:**
```bash
# Lock clocks to maximum performance
sudo jetson_clocks

# Set performance mode (0 = MAXN)
sudo nvpmodel -m 0
```

## ROS 2 Middleware Configuration

### Cyclone DDS Configuration (Recommended)

Cyclone DDS is Autoware's recommended middleware.

**1. Kernel network buffers:**

```bash
# Apply immediately
sudo sysctl -w net.core.rmem_max=2147483647
sudo sysctl -w net.ipv4.ipfrag_time=3
sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728

# Make persistent across reboots
sudo tee /etc/sysctl.d/10-cyclone-max.conf > /dev/null << EOF
net.core.rmem_max=2147483647
net.ipv4.ipfrag_time=3
net.ipv4.ipfrag_high_thresh=134217728
EOF
```

**2. Configuration file**, saved as `~/cyclonedds.xml`:

```xml
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config"
  xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
  xsi:schemaLocation="https://cdds.io/config
  https://raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/master/etc/cyclonedds.xsd">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface autodetermine="false" name="lo"
          priority="default" multicast="default" />
      </Interfaces>
      <AllowMulticast>default</AllowMulticast>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Internal>
      <SocketReceiveBufferSize min="10MB"/>
      <Watermarks>
        <WhcHigh>500kB</WhcHigh>
      </Watermarks>
    </Internal>
  </Domain>
</CycloneDDS>
```

`name="lo"` keeps traffic on one machine; for several, use your network
interface instead (`ip link show` lists them).

**3. Environment variables:**

```bash
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
echo 'export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml' >> ~/.bashrc
source ~/.bashrc
```

**4. Optional, ROS domain ID**, different per vehicle (1-255) when several share
a network:

```bash
echo 'export ROS_DOMAIN_ID=0' >> ~/.bashrc
```

**Important:** Do NOT set `ROS_LOCALHOST_ONLY=1` - it has known compatibility issues with Autoware.

### FastDDS Configuration (Alternative)

Autoware's documentation primarily supports CycloneDDS, but FastDDS also works:

```bash
sudo apt install ros-humble-rmw-fastrtps-cpp
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
```

## Custom Build Options

### Debug Build

```bash
cd ~/AutoSDV
colcon build \
  --base-paths src \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### Selective Package Building

```bash
# Build only vehicle interface packages
colcon build --packages-select \
  autosdv_vehicle_interface \
  autosdv_vehicle_launch

# Build package and all its dependencies
colcon build --packages-up-to autosdv_launch
```

## Troubleshooting Manual Installations

### Missing ROS Dependencies

```bash
rosdep update --rosdistro=humble
cd ~/AutoSDV
rosdep install --from-paths src --ignore-src -r -y
```

### Permission Issues

For USB sensors, CAN bus and serial ports:

```bash
sudo usermod -aG dialout $USER    # Serial ports, GPS
sudo usermod -aG plugdev $USER    # USB devices
sudo usermod -aG video $USER      # Cameras

# Log out and back in for changes to take effect
```

### Build Failures

```bash
# Clean build artifacts
rm -rf build install log

# Verbose output
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_VERBOSE_MAKEFILE=ON

# One package at a time, so errors do not interleave
colcon build --executor sequential
```

## Verification

```bash
# Check ROS 2 installation
ros2 --version

# Check Autoware installation (Debian)
dpkg -l | grep autoware

# Check Autoware installation (source build)
source ~/autoware_ws/install/setup.bash
ros2 pkg list | grep autoware

# Check sensor drivers
ros2 pkg list | grep velodyne
ros2 pkg list | grep nmea

# Test AutoSDV build
cd ~/AutoSDV
colcon test --packages-select autosdv_launch
```

## Next Steps

[On the Vehicle](../../running/on-the-vehicle.md) to launch the system, or the
[Development Guide](../../guides/development.md).
