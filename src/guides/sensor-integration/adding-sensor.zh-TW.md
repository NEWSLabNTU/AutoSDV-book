<!--
Translation Metadata:
- Source file: adding-sensor.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 新增感測器

讓 AutoSDV 支援一種它尚未支援的感測器的檢查清單。每一步都以 **Seyond Robin-W** LiDAR 為例，說明它如何經過同一個檔案接入。

在以下路徑中，`<kit>` 是 [`src/sensor_kit/autosdv_sensor_kit_launch`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764)，`<car>` 是 `src/param/autoware_individual_params/individual_params/config/<vehicle_id>`。

## 整合檢查清單

### 1. 驅動程式

把驅動程式加入為子模組，並在更動 AutoSDV 之前先單獨執行它：

```bash
cd ~/AutoSDV
git submodule add <driver_repository_url> src/sensor_component/external/<driver>
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select <driver_package>
source install/setup.bash
ros2 launch <driver_package> <launch_file>
```

在第二個終端機中，檢查頻率與一則訊息：

```bash
ros2 topic hz /<driver_topic>
ros2 topic echo /<driver_topic> --once
```

Robin-W 的驅動程式是 [`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed)。它以 `PointXYZIRCAEDT` 配置發佈 `sensor_msgs/PointCloud2`，其中每個點的時間偏移量讓 CUDA 管線能修正掃描期間的車輛運動。它的網路設定在 [LiDAR 感測器](./lidar.md)中。

### 2. 安裝位置

量測感測器相對於 `sensor_kit_base_link` 的位置：`x` 向前、`y` 向左、`z` 向上，單位為公尺。如果感測器自己的軸向不同，也要求出旋轉。Robin-W 就是如此：

| 軸 | Robin-W | ROS (REP-103) |
|---|---|---|
| X | 上 | 前 |
| Y | 右 | 左 |
| Z | 前 | 上 |

180° 的 roll 與 -90° 的 pitch 會把一組軸向轉成另一組；沒有它們，點雲在 RViz 中會直立起來。

### 3. 校正項目

請把感測器加入 **每一台** 車的校正檔以及 `config/default`：機器人描述是共用的，所以缺少該項目的車會無法啟動。

**檔案**：`<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml`

```yaml
sensor_kit_base_link:
  your_sensor:
    x: 0.15
    y: 0.0
    z: 0.20
    roll: 0.0     # 弧度
    pitch: 0.0
    yaw: 0.0
```

car B 的 Robin-W 項目是 `roll: 3.14159`、`pitch: -1.5708`，位置仍然是零，因為還沒有在那台車上量測過。

### 4. 機器人描述

**檔案**：`<kit>/autosdv_sensor_kit_description/urdf/sensor_kit.xacro`，它由這六個數字建立感測器的座標系（Robin-W 是 `robin_w`）：

```xml
<joint name="your_sensor_joint" type="fixed">
  <origin
    xyz="${calibration['sensor_kit_base_link']['your_sensor']['x']}
         ${calibration['sensor_kit_base_link']['your_sensor']['y']}
         ${calibration['sensor_kit_base_link']['your_sensor']['z']}"
    rpy="${calibration['sensor_kit_base_link']['your_sensor']['roll']}
         ${calibration['sensor_kit_base_link']['your_sensor']['pitch']}
         ${calibration['sensor_kit_base_link']['your_sensor']['yaw']}"
  />
  <parent link="sensor_kit_base_link"/>
  <child link="your_sensor"/>
</joint>
<link name="your_sensor"/>
```

!!! warning "這個檔案中的註解"

    不要在這裡的 XML 註解中寫半形冒號後接空格。註解最後會進入一個啟動參數，然後堆疊就永遠無法啟動。

### 5. 啟動項目

**檔案**：`<kit>/autosdv_sensor_kit_launch/launch/<type>.launch.xml`，其中 `<type>` 是 `lidar`、`camera`、`imu` 或 `gnss`。它會啟動所選型號的驅動程式；對 LiDAR 而言是 `lidar_model`，它來自該車的 `sensor_suite`（例如 `robin_zed`）：

```xml
<group if="$(eval &quot;'$(var lidar_model)'=='your_sensor'&quot;)">
  <include file="$(find-pkg-share your_driver)/launch/your_sensor.launch.xml"
           if="$(var launch_driver)">
    <arg name="frame_id" value="your_sensor"/>
  </include>
</group>
```

驅動程式的 `frame_id` 必須是步驟 4 中的 link 名稱。這個檔案在 `/sensing/lidar` 命名空間中執行，所以相對主題 `points` 最後會位於 `/sensing/lidar/points`，而 Robin-W 的 `iv_points` 位於 `/sensing/lidar/iv_points`。請把驅動程式自己的參數放在 `<kit>/autosdv_sensor_kit_launch/config/` 中。

### 6. 點雲前處理器

僅適用於 LiDAR。Autoware 讀取 `/sensing/lidar/concatenated/pointcloud`，它由前處理器依型號查出原始主題，並以 `base_link` 發佈。

**檔案**：`<kit>/autosdv_sensor_kit_launch/launch/pointcloud_preprocessor.launch.py`

```python
LIDAR_TOPICS = {
    "vlp32c": "/sensing/lidar/velodyne_points",
    "vlp16": "/sensing/lidar/velodyne_points",
    "cube1": "/sensing/lidar/bf_lidar/points_raw",
    "robin-w": "/sensing/lidar/iv_points",
    "your_sensor": "/sensing/lidar/points",
}
```

只有當它的點帶有時間偏移量（`PointXYZIRCAEDT`）時，才把該型號也加入 `DESKEWABLE`；`pointcloud_backend:=cuda` 需要它。

### 7. 感測器組合

選用。`lidar_model:=your_sensor` 已經可以運作。若要用一個名稱選取整組感測器，請新增一個感測器組合：在 `<kit>/autosdv_sensor_kit_launch/launch/sensing.launch.xml` 中加入一段 `suite_*` 值，從既有的組合複製而來。然後在 `<car>/autosdv.preset.yaml` 中把它設為某台車的預設值。

### 8. 整合測試

```bash
just build
just launch vehicle_id:=<car> lidar_model:=your_sensor
```

```bash
ros2 topic hz /sensing/lidar/points                      # 驅動程式
ros2 topic hz /sensing/lidar/concatenated/pointcloud     # Autoware 讀取的主題
ros2 run tf2_ros tf2_echo sensor_kit_base_link your_sensor
```

在 RViz 中，把固定座標系設為 `base_link`：地板必須是平坦的且位於車輛下方，而站在前方的人必須出現在前方。

## 疑難排解

| 症狀 | 檢查 |
|---|---|
| 點雲是旋轉的或上下顛倒 | 校正中的旋轉，以及感測器自己的軸向 |
| 缺少原始主題 | 單獨執行驅動程式（步驟 1），再檢查網路或 USB 連接 |
| 原始主題正常，`concatenated/pointcloud` 不正常 | `LIDAR_TOPICS` 項目（步驟 6） |
| 沒有到感測器的轉換 | link 名稱與驅動程式的 `frame_id` 是否一致 |
| 更改 URDF 後堆疊無法啟動 | 這台車的檔案缺少校正鍵，或註解中有半形冒號加空格 |

紀錄在 `play_log/latest/` 中。已支援感測器的設定：[LiDAR](./lidar.md)、[相機](./camera.md)、[IMU](./imu.md)、[GNSS](./gnss.md)。
