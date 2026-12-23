<!--
Translation Metadata:
- Source file: manual-environment.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 手動設定與客製化

自動設定的替代方案與補充，用於從原始碼建置 Autoware、即時效能調校或自訂 DDS
配置。**大多數使用者應使用[自動設定](./overview.md)**。

## 自動設定的內容

[`./setup.sh`]([[ autosdv_src ]]/setup.sh) 已安裝的內容（附理由的完整清單是
[`setup/autosdv_setup/registry.py`]([[ autosdv_src ]]/setup/autosdv_setup/registry.py)，由 `./setup.sh --list` 印出）：

- ROS 2 Humble (`ros-humble-desktop`) 與開發工具 (colcon、rosdep、vcstool)
- **Autoware 1.5.0** Debian 套件，來自 `autoware-localrepo` 的發行版
- Rust 工具鏈與 `colcon-cargo-ros2`，缺少它們時 Rust 套件會被靜默略過
- `play_launch`，啟動協調器
- 透過 rosdep 解析工作空間的 ROS 相依套件，包括 Velodyne、NMEA 與 serial 驅動程式
- 開發工具：git-lfs、pre-commit、clang-format、PlotJuggler
- Python 相依套件：Adafruit-PCA9685、simple-pid
- GeographicLib 與 egm2008-1 大地水準面資料
- CycloneDDS 所需的核心 socket 緩衝區，以及持續生效的 loopback 多播設定
- u-blox GNSS udev 規則（僅 vehicle 設定檔）

選用而不被任何設定檔選取的步驟：ZED SDK、Blickfeld Scanner Library、
TensorRT 引擎預先編譯，以及 TurboVNC/VirtualGL。

## 先決條件

1. **作業系統已準備好**（參閱[目標機器](./overview.md#目標機器)）
2. **已安裝 ZED SDK**（如果使用 ZED 相機，參閱 [ZED SDK 安裝](./zed-sdk.md)）

## Autoware 原始碼建置

若要修改 Autoware 本身，請從原始碼建置，而不使用 `/opt/autoware/1.5.0` 中的
Debian 套件。

!!! warning "請完全對上被鎖定的版本"

    AutoSDV 的版本鎖定在 [`versions.yaml`]([[ autosdv_src ]]/versions.yaml)：

    ```bash
    ./scripts/version/get-version.sh autoware.version   # 1.5.0
    ```

    `1.5.0` 是 `autowarefoundation/autoware` 上的一個**標籤**（也是其
    `autoware.repos` 鎖定的 `autoware_core` 版本），不是分支：
    `-b release/1.5.0` 無法解析。要重現打包時的建置，請用
    [`NEWSLabNTU/autoware`](https://github.com/NEWSLabNTU/autoware) 的
    `1.5.0-ws` 分支，也就是該標籤加上子模組接線。在其他版本上從原始碼建置可以
    編譯，但會在執行時因訊息與啟動參數的變更而失敗。

### 步驟 1：Autoware 儲存庫複製

```bash
mkdir -p ~/autoware_ws/src
cd ~/autoware_ws
git clone https://github.com/autowarefoundation/autoware.git -b 1.5.0
```

### 步驟 2：相依套件安裝

```bash
cd autoware
./setup-dev-env.sh
```

它會安裝 CUDA、cuDNN 與 TensorRT（有 NVIDIA GPU 時）、ROS 2 Humble 與 Autoware
的其他相依套件。

### 步驟 3：儲存庫匯入

```bash
mkdir -p src
vcs import src < autoware.repos
```

### 步驟 4：ROS 相依套件安裝

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro humble
```

### 步驟 5：Autoware 建置

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

約需 30-60 分鐘，取決於核心數與是否建置感知套件。

### 步驟 6：工作空間載入

```bash
echo "source ~/autoware_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

在其他位置建置的 Autoware 也一樣：在建置 AutoSDV 之前先 source 它的工作空間。

## 系統最佳化

為部署中的車輛取得即時效能：

**1. CPU 調節器：**
```bash
sudo apt install cpufrequtils
echo 'GOVERNOR="performance"' | sudo tee /etc/default/cpufrequtils
sudo systemctl restart cpufrequtils
```

**2. 系統限制：**

新增至 `/etc/security/limits.conf`：
```
* soft memlock unlimited
* hard memlock unlimited
* soft rtprio 99
* hard rtprio 99
```

**3. Jetson 時脈與電源模式：**
```bash
# 將時脈鎖定在最高效能
sudo jetson_clocks

# 設定效能模式 (0 = MAXN)
sudo nvpmodel -m 0
```

## ROS 2 中介軟體配置

### Cyclone DDS 配置（建議）

Cyclone DDS 是 Autoware 建議的中介軟體。

**1. 核心網路緩衝區：**

```bash
# 立即套用
sudo sysctl -w net.core.rmem_max=2147483647
sudo sysctl -w net.ipv4.ipfrag_time=3
sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728

# 重開機後仍然有效
sudo tee /etc/sysctl.d/10-cyclone-max.conf > /dev/null << EOF
net.core.rmem_max=2147483647
net.ipv4.ipfrag_time=3
net.ipv4.ipfrag_high_thresh=134217728
EOF
```

**2. 配置檔案**，儲存為 `~/cyclonedds.xml`：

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

`name="lo"` 讓流量留在單機上；多台機器時請改用你的網路介面（`ip link show` 會
列出它們）。

**3. 環境變數：**

```bash
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
echo 'export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml' >> ~/.bashrc
source ~/.bashrc
```

**4. 選用：ROS domain ID**，多輛車共用網路時每輛車不同（1-255）：

```bash
echo 'export ROS_DOMAIN_ID=0' >> ~/.bashrc
```

**重要：** 請勿設定 `ROS_LOCALHOST_ONLY=1`，它與 Autoware 有已知的相容性問題。

### FastDDS 配置（替代方案）

Autoware 文件主要支援 CycloneDDS，但 FastDDS 也可以使用：

```bash
sudo apt install ros-humble-rmw-fastrtps-cpp
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
```

## 自訂建置選項

### 除錯建置

```bash
cd ~/AutoSDV
colcon build \
  --base-paths src \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### 選擇性套件建置

```bash
# 只建置車輛介面套件
colcon build --packages-select \
  autosdv_vehicle_interface \
  autosdv_vehicle_launch

# 建置套件及其所有相依套件
colcon build --packages-up-to autosdv_launch
```

## 手動安裝疑難排解

### 缺少 ROS 相依套件

```bash
rosdep update --rosdistro=humble
cd ~/AutoSDV
rosdep install --from-paths src --ignore-src -r -y
```

### 權限問題

USB 感測器、CAN 匯流排與串列埠：

```bash
sudo usermod -aG dialout $USER    # 串列埠、GPS
sudo usermod -aG plugdev $USER    # USB 裝置
sudo usermod -aG video $USER      # 相機

# 登出再登入，讓變更生效
```

### 建置失敗

```bash
# 清除建置產物
rm -rf build install log

# 詳細輸出
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_VERBOSE_MAKEFILE=ON

# 一次一個套件，錯誤訊息才不會交錯
colcon build --executor sequential
```

## 驗證

```bash
# 檢查 ROS 2 安裝
ros2 --version

# 檢查 Autoware 安裝（Debian）
dpkg -l | grep autoware

# 檢查 Autoware 安裝（原始碼建置）
source ~/autoware_ws/install/setup.bash
ros2 pkg list | grep autoware

# 檢查感測器驅動程式
ros2 pkg list | grep velodyne
ros2 pkg list | grep nmea

# 測試 AutoSDV 建置
cd ~/AutoSDV
colcon test --packages-select autosdv_launch
```

## 下一步

[在車上執行](../../running/on-the-vehicle.md)以啟動系統，或看[開發指南](../../guides/development.md)。
