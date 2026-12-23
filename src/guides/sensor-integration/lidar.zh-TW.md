<!--
Translation Metadata:
- Source file: lidar.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# LiDAR 感測器

每款 LiDAR 的網路、座標系、驅動程式與參數。各型號能供應堆疊的哪個部分，參閱[感測器能力對照表](../../reference/hardware/sensor-capability-matrix.md)。

同一時間只執行一顆 LiDAR。它由車輛的感測器組合選擇，而 `lidar_model` 會覆寫感測器組合：`robin-w`、`vlp16`、`vlp32c` 或 `cube1`。

除非路徑另有說明，這裡提到的檔案都在 [`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch) 中。

## Robin-W

| | |
|---|---|
| LiDAR 位址 | `172.168.1.10`（`launch/lidar.launch.xml` 中的 `robin_w_device_ip`），UDP 連接埠 8010 |
| 電腦位址 | `172.168.1.100/24`，在 Jetson 的 `eno1` 上 |
| 原始主題、座標系 | `/sensing/lidar/iv_points`、`robin_w` |
| 設定 | `launch/seyond_robin_w.launch.xml` |

### 座標轉換

Robin-W 自己的軸向是 x 向上、y 向右、z 向前。它的校正項目必須帶有轉到 ROS 軸向（x 向前、y 向左、z 向上）的旋轉：

```yaml
sensor_kit_base_link:
  robin_w:
    roll: 3.14159
    pitch: -1.5708
    yaw: 0.0
```

[整合範例](./integration-walkthrough.md)說明了這個旋轉。

### Robin-W 驅動程式

驅動程式是套件 `seyond`，位於子模組 [`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed) 中。它發佈 `PointXYZIRCAEDT`，其中帶有去畸變所需的每點時間。這個配置由 CMake 選項 `POINT_TYPE` 決定：以 `PointXYZIRC` 建置的驅動程式，其點雲無法去畸變，而且使用 `pointcloud_backend:=cuda` 時，前處理器會在執行期拒絕它的點雲。

### 時鐘同步

Robin-W 用它自己的時鐘為點標記時間戳。Jetson 在 `eno1` 上透過 PTP 提供時間：

```bash
./setup.sh --run --only robin-w-ptp --yes
systemctl is-active ptp4l phc2sys          # 兩者都應為：active
```

開機後，LiDAR 需要約 2.5 分鐘才能同步。LiDAR 自己的 PTP 設定，以及它一直無法同步時該怎麼做，在 AutoSDV 儲存庫的 [`docs/guides/robin_w_ptp.md`]([[ autosdv_src ]]/docs/guides/robin_w_ptp.md) 中。

### 垂直視野

水平視野是 120°：驅動程式會丟棄 ±60° 以外的點。垂直視野則 **未經查證**：25° 與 70° 都曾被公布過，而驅動程式沒有設定限制。一份錄製就能確定它，因為驅動程式會發佈每個點的仰角：

```bash
python3 scripts/sensor/inspect_rings.py <bag> --topic /sensing/lidar/iv_points
```

## Velodyne VLP-16

| | |
|---|---|
| LiDAR 位址 | `192.168.10.11`（`sensor_ip`），UDP 連接埠 2368 |
| 電腦位址 | 該子網路上的任何位址（`host_ip: 0.0.0.0`） |
| 原始主題、座標系 | `/sensing/lidar/velodyne_points`、`vlp16` |
| 設定 | `config/VLP16.param.yaml`：600 rpm、`return_mode: SingleStrongest`、`min_range` 0.3 m |

驅動程式不會設定感測器（`setup_sensor: false`），所以感測器本身必須設定為把資料送到這台電腦。

`calibration_file` 是 `VLP16_hires.yaml`，因為 car A 上的是 **Hi-Res** 型號，它的 16 道雷射涵蓋 ±10°。標準的 VLP-16 涵蓋 ±15°，需要 `VLP16.yaml`；用錯檔案時，每個點的仰角會偏差三分之一以上。

## Velodyne VLP-32C

| | |
|---|---|
| LiDAR 位址 | `192.168.7.10`（`sensor_ip`），UDP 連接埠 2368 |
| 電腦位址 | `192.168.7.1/24`（`host_ip`） |
| 原始主題、座標系 | `/sensing/lidar/velodyne_points`、`vlp32c` |
| 設定 | `config/VLP32.param.yaml`：600 rpm、`return_mode: Dual`、`min_range` 0.3 m |

如果你的感測器在另一個位址，請更改感測器的位址或 `sensor_ip`。

隨附的 `vlp32c` 校正項目的 yaw 為 -0.2210 rad（-12.66°），是由重播推導而來，而不是量測的；推導過程在 AutoSDV 儲存庫的 [`docs/reports/cuda-ndt-coss-replay.md`]([[ autosdv_src ]]/docs/reports/cuda-ndt-coss-replay.md) 中。它的位置沒有量測過。

### Velodyne 驅動程式

兩款 Velodyne 都使用 Nebula（`nebula_ros`），它是 Autoware 的一部分：不需要安裝或建置任何東西。它發佈 `PointXYZIRCAEDT`。

## Blickfeld Cube1

| | |
|---|---|
| LiDAR 位址 | `192.168.26.26`（`host`） |
| 電腦位址 | `192.168.26.1/24` |
| 原始主題、座標系 | `/sensing/lidar/bf_lidar/points_raw`、`cube1` |
| 設定 | `config/cube1.param.yaml` |
| 驅動程式 | `blickfeld_driver`，位於 [`src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5/`]([[ autosdv_src ]]/src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5) |
| 函式庫 | `./setup.sh --run --only blickfeld`；選擇這個步驟即表示接受該函式庫的授權條款 |

!!! note

    目前的車輛都沒有搭載 Cube1，因此它的啟動檔未經實機測試。

## 主機網路

在 LiDAR 的網路介面上為電腦設定位址，然後檢查連線：

```bash
sudo ip addr add 172.168.1.100/24 dev eno1     # 你的 LiDAR 所對應的位址
sudo ip link set eno1 up
ping 172.168.1.10
```

這項設定在重新開機後會消失。

## 僅啟動驅動程式

```bash
source install/setup.bash

# Robin-W，發佈 /iv_points
ros2 launch autosdv_sensor_kit_launch seyond_robin_w.launch.xml

# Velodyne，發佈 /velodyne_points（VLP-32C 請用 VLP32 與 VLP32.param.yaml）
ros2 launch nebula_ros velodyne_launch_all_hw.xml sensor_model:=VLP16 \
  config_file:=$(ros2 pkg prefix --share autosdv_sensor_kit_launch)/config/VLP16.param.yaml
```

少了感測器套件的命名空間，這些主題就沒有 `/sensing/lidar` 前綴。

## 前處理鏈

`launch/pointcloud_preprocessor.launch.py` 把原始主題轉成位於 `base_link` 的 `/sensing/lidar/concatenated/pointcloud`。使用 `pointcloud_backend:=cpu` 時，它只轉換點雲。使用 `cuda` 時，它還會裁掉車輛自身、去畸變並濾除離群點；參閱 [CUDA 點雲管線](../cuda-pipeline.md)。

**只支援一顆 LiDAR。** 這條鏈接受一個原始主題，並以直通節點結尾，而不是 Autoware 的串接器，因為後者會拒絕單一輸入。`sensor_kit_calibration.yaml` 可以存放第二顆 LiDAR 的姿態，但它的點雲不會被合併。

## 2D 掃描輸出

`publish_scan:=true` 會從點雲的一個環抽取 `LaserScan`，供 `pose_source:=mcl` 使用：

| 參數 | 預設值 | 意義 |
|---|---|---|
| `publish_scan` | `false` | 發佈掃描 |
| `scan_ring` | 無 | 要抽取的環。請用 [`scripts/sensor/inspect_rings.py`]([[ autosdv_src ]]/scripts/sensor/inspect_rings.py) 量測 |
| `scan_input_topic` | `/sensing/lidar/top/pointcloud_raw_ex` | 設為你的 LiDAR 的原始主題 |
| `scan_topic` | `/scan_raw` | 輸出 |

它只在 Velodyne 型號上有意義，因為它們的環是固定仰角。Robin-W 的 `channel` 欄位是在掃描樣式中的位置，不是仰角，而且沒有任何機制會阻止你在它上面啟用這項功能。參閱[定位方法](../localization-methods.md#由-3d-lidar-產生掃描資料)。

## 受限的視野

NDT 把每一幀掃描與點雲地圖匹配，而掃描只有在含有結構的地方才能約束姿態。Robin-W 與 Cube1 只看得到前方的錐形範圍。在走廊或建築物旁，這已經足夠；穿越空曠地面時，估計會倚賴 IMU 與輪速，在轉彎時最為明顯。建立地圖也比較困難，因為迴路閉合需要重疊的視野。參閱 [NDT 調校](../ndt-tuning.md)與[定位診斷](../localization-diagnostics.md)。
