<!--
Translation Metadata:
- Source file: manual-environment.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 手動設定與客製化

本指南涵蓋進階配置選項與自動化安裝的替代方案。**大多數使用者應使用[自動設定](./overview.md)**。

## 手動設定的使用情境

在以下情況使用手動設定：
- **自訂 Autoware**：從原始碼建置 Autoware 以修改核心組件
- **效能調校**：用於生產部署的即時最佳化
- **自訂 DDS 配置**：特定的網路需求
- **開發工具**：額外的除錯與效能分析公用程式
- **非標準安裝路徑**：自訂目錄結構

## 自動設定的內容

在繼續之前，請了解 [`./setup.sh`]([[ autosdv_src ]]/setup.sh) 已安裝的內容。權威的清單是步驟註冊表本身，
也就是 [`setup/autosdv_setup/registry.py`]([[ autosdv_src ]]/setup/autosdv_setup/registry.py)；`./setup.sh --list` 會把它印出來，
每個步驟都附上理由。摘要如下：

- ROS 2 Humble (`ros-humble-desktop`) 與開發工具 (colcon、rosdep、vcstool)
- **Autoware 1.5.0** Debian 套件，來自 `autoware-localrepo` 的發行版
- Rust 工具鏈與 `colcon-cargo-ros2`，缺少它們時 Rust 套件會被靜默略過
- `play_launch`，啟動協調器
- 透過 rosdep 解析工作空間的 ROS 相依套件，這也是為什麼這裡沒有個別驅動程式的
  apt 步驟：Velodyne、NMEA 與 serial 驅動程式全都從 `src/` 下的套件清單解析而來
- 開發工具：git-lfs、pre-commit、clang-format、PlotJuggler
- Python 相依套件：Adafruit-PCA9685、simple-pid
- GeographicLib 與 egm2008-1 大地水準面資料
- CycloneDDS 所需的核心 socket 緩衝區，以及持續生效的 loopback 多播設定
- u-blox GNSS udev 規則（僅 vehicle 設定檔）

選用而不被任何設定檔選取的步驟：ZED SDK、Blickfeld Scanner Library、
TensorRT 引擎預先編譯，以及 TurboVNC/VirtualGL。

以下的手動步驟提供此自動設定的替代方案或補充。

## 先決條件

1. **作業系統已準備好**（參閱[目標機器](./overview.md#目標機器)）
2. **已安裝 ZED SDK**（如果使用 ZED 相機，參閱 [ZED SDK 安裝](./zed-sdk.md)）

## Autoware 原始碼建置

自動設定會安裝 Autoware Debian 套件，安裝位置為 `/opt/autoware/1.5.0`。
若要修改 Autoware 核心組件，請改為從原始碼建置。

!!! warning "請完全對上被鎖定的版本"

    AutoSDV 的版本鎖定記錄在儲存庫根目錄的 [`versions.yaml`]([[ autosdv_src ]]/versions.yaml)：

    ```bash
    ./scripts/version/get-version.sh autoware.version   # 1.5.0
    ```

    `1.5.0` 是 `autowarefoundation/autoware` 上的一個**標籤**，不是 `release/`
    分支；帶日期的 `release/*` 分支（`release/2025.02` 及更早）是舊的命名方式，
    而 `-b release/1.5.0` 無法解析。

    這個數字同時也是 `autoware_core` 的版本，由該標籤的 `autoware.repos` 鎖定。
    自動設定所安裝的 Debian 套件是由
    [`NEWSLabNTU/autoware`](https://github.com/NEWSLabNTU/autoware) 的
    `1.5.0-ws` 分支建置而來，那是該標籤加上子模組的接線；如果你想重現打包時的
    建置而非單純的原始碼建置，請用它。

    在不同版本上從原始碼建置可以編譯成功，但會在執行時因訊息定義與啟動參數的
    變更而失敗。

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

此腳本會安裝：
- CUDA、cuDNN、TensorRT（如果偵測到 NVIDIA GPU）
- ROS 2 Humble 與開發工具
- GeographicLib 與其他 Autoware 相依套件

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

建置時間：30-60 分鐘，取決於 CPU 核心數與是否建置感知套件。

### 步驟 6：工作空間載入

```bash
echo "source ~/autoware_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 自訂 Autoware 路徑

如果你在自訂位置建置 Autoware，只要在建置 AutoSDV 之前先 source Autoware 工作空間，AutoSDV 就會自動偵測到它。

## 系統最佳化

### 即時效能調校

對於生產部署，配置系統以達到即時效能：

**1. 配置 CPU 調節器：**
```bash
sudo apt install cpufrequtils
echo 'GOVERNOR="performance"' | sudo tee /etc/default/cpufrequtils
sudo systemctl restart cpufrequtils
```

**2. 增加系統限制：**

新增至 `/etc/security/limits.conf`：
```
* soft memlock unlimited
* hard memlock unlimited
* soft rtprio 99
* hard rtprio 99
```

**3. Jetson 特定最佳化：**
```bash
# 將時脈鎖定在最高效能
sudo jetson_clocks

# 設定效能模式 (0 = MAXN)
sudo nvpmodel -m 0
```

## ROS 2 中介軟體配置

### Cyclone DDS 配置（建議）

Cyclone DDS 是 Autoware 的建議中介軟體。請按照以下步驟進行最佳配置：

**1. 配置核心網路緩衝區：**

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

**2. 建立 CycloneDDS 配置檔案：**

儲存為 `~/cyclonedds.xml`：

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

**注意：** `name="lo"` 配置使用loopback 介面進行單機操作。對於多機設定，請變更為你的網路介面（例如 `eth0`、`wlan0` 或 `enp0s31f6`）。使用 `ip link show` 列出可用的介面。

**3. 設定環境變數：**

```bash
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
echo 'export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml' >> ~/.bashrc
source ~/.bashrc
```

**4. 選用：設定 ROS Domain ID：**

對於多車輛設定，為每輛車使用不同的 domain ID（1-255）：

```bash
echo 'export ROS_DOMAIN_ID=0' >> ~/.bashrc
```

**重要：** 請勿設定 `ROS_LOCALHOST_ONLY=1`，它與 Autoware 有已知的相容性問題。

### FastDDS 配置（替代方案）

FastDDS 是替代的中介軟體。注意：Autoware 文件主要支援 CycloneDDS。

```bash
sudo apt install ros-humble-rmw-fastrtps-cpp
echo 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
```

## 自訂建置選項

### 除錯建置

使用除錯符號建置 AutoSDV 以進行開發：

```bash
cd ~/AutoSDV
colcon build \
  --base-paths src \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### 選擇性套件建置

僅建置特定套件以節省時間：

```bash
# 只建置車輛介面套件
colcon build --packages-select \
  autosdv_vehicle_interface \
  autosdv_vehicle_launch

# 建置套件及其所有相依套件
colcon build --packages-up-to autosdv_launch
```

### 交叉編譯

在 x86_64 主機上交叉編譯至 Jetson：

```bash
colcon build \
  --cmake-args \
  -DCMAKE_TOOLCHAIN_FILE=/path/to/jetson-toolchain.cmake \
  -DCMAKE_BUILD_TYPE=Release
```

## 額外開發工具

自動設定會安裝基本開發工具。為進階開發新增更多工具：

```bash
# 程式碼品質工具
sudo apt install python3-autopep8 cppcheck

# 除錯與效能分析
sudo apt install gdb valgrind heaptrack

# 建置加速（可減少 50% 的建置時間）
sudo apt install ccache
echo 'export CC="ccache gcc"' >> ~/.bashrc
echo 'export CXX="ccache g++"' >> ~/.bashrc

# 進階視覺化
sudo apt install ros-humble-rqt ros-humble-rqt-common-plugins
```

## 環境變數

對開發有用的環境變數：

```bash
# CUDA 路徑（未使用 Debian 版 Autoware 時）
export CUDA_HOME=/usr/local/cuda
export PATH=$CUDA_HOME/bin:$PATH
export LD_LIBRARY_PATH=$CUDA_HOME/lib64:$LD_LIBRARY_PATH
```

將這些新增至 `~/.bashrc` 以保持持久性。

**注意：** `ROS_DOMAIN_ID` 與 `RMW_IMPLEMENTATION` 在上方的 ROS 2 中介軟體配置一節中設定。

## 手動安裝疑難排解

### 缺少 ROS 相依套件

如果在手動安裝後遇到缺少套件的錯誤：

```bash
# 更新 rosdep 資料庫
rosdep update --rosdistro=humble

# 安裝缺少的相依套件
cd ~/AutoSDV
rosdep install --from-paths src --ignore-src -r -y
```

### 函式庫路徑問題

對於安裝在非標準路徑的函式庫：

```bash
# 加入自訂函式庫路徑
echo "/usr/local/lib" | sudo tee /etc/ld.so.conf.d/local.conf
sudo ldconfig

# 確認找得到函式庫
ldconfig -p | grep <library_name>
```

### 權限問題

對於裝置存取（USB 感測器、CAN 匯流排、串列埠）：

```bash
# 將使用者加入所需群組
sudo usermod -aG dialout $USER    # 串列埠、GPS
sudo usermod -aG plugdev $USER    # USB 裝置
sudo usermod -aG video $USER      # 相機

# 登出再登入，讓變更生效
```

### 建置失敗

如果 colcon build 失敗：

```bash
# 清除建置產物
rm -rf build install log

# 嘗試以詳細輸出建置
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_VERBOSE_MAKEFILE=ON

# 逐一建置，以便看清錯誤
colcon build --executor sequential
```

## 驗證

手動設定後，驗證你的安裝：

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

- 返回[軟體安裝](./overview.md)以完成標準工作流程
- 參閱[在車上執行](../../running/on-the-vehicle.md)以啟動與操作系統
- 查看[開發指南](../../guides/development.md)以了解開發工作流程
