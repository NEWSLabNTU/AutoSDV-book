<!--
Translation Metadata:
- Source file: lidar.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# LiDAR 感測器

每款 LiDAR 的網路、座標系、驅動程式與參數；各型號能供應堆疊的哪些部分，見[感測器能力對照表](../../reference/hardware/sensor-capability-matrix.md)。同一時間只執行一顆 LiDAR，由感測器組合或 `lidar_model`（`robin-w`、`vlp16`、`vlp32c`、`cube1`）選擇。除非路徑另有說明，檔案都在 [`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch) 中。

## Robin-W

| | |
|---|---|
| LiDAR 位址 | `172.168.1.10`（`launch/lidar.launch.xml` 中的 `robin_w_device_ip`），UDP 連接埠 8010 |
| 電腦位址 | `172.168.1.100/24`，在 Jetson 的 `eno1` 上 |
| 原始主題、座標系 | `/sensing/lidar/iv_points`、`robin_w` |
| 水平視野 | 120°：驅動程式會丟棄 ±60° 以外的點 |
| 設定 | `launch/seyond_robin_w.launch.xml` |

### 座標轉換

Robin-W 的軸向是 x 向上、y 向右、z 向前；它的校正項目必須把它們旋轉到 ROS 軸向（x 向前、y 向左、z 向上）：

```yaml
sensor_kit_base_link:
  robin_w:
    roll: 3.14159
    pitch: -1.5708
    yaw: 0.0
```

### Robin-W 驅動程式

子模組 [`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed) 中的套件 `seyond` 發佈 `PointXYZIRCAEDT`，帶有去畸變所需的每點時間。CMake 選項 `POINT_TYPE` 決定配置：以 `PointXYZIRC` 建置的點雲無法去畸變，`pointcloud_backend:=cuda` 會在執行期拒絕它。

### 時鐘同步

Robin-W 以自己的時鐘為點標記時間戳；Jetson 在 `eno1` 上提供 PTP 時間：

```bash
./setup.sh --run --only robin-w-ptp --yes
systemctl is-active ptp4l phc2sys          # 兩者都應為：active
```

LiDAR 開機約 2.5 分鐘後同步。它自己的 PTP 設定，以及一直無法同步時的處理：[`docs/guides/robin_w_ptp.md`]([[ autosdv_src ]]/docs/guides/robin_w_ptp.md)。

## Velodyne VLP-16

| | |
|---|---|
| LiDAR 位址 | `192.168.10.11`（`sensor_ip`），UDP 連接埠 2368 |
| 電腦位址 | 該子網路上的任何位址（`host_ip: 0.0.0.0`） |
| 原始主題、座標系 | `/sensing/lidar/velodyne_points`、`vlp16` |
| 設定 | `config/VLP16.param.yaml`：600 rpm、`return_mode: SingleStrongest`、`min_range` 0.3 m |

驅動程式不會設定感測器（`setup_sensor: false`）：請自行把感測器設定為送資料到這台電腦。

`calibration_file` 是 `VLP16_hires.yaml`：car A 上的是 **Hi-Res** 型號，16 道雷射涵蓋 ±10°。標準 VLP-16 涵蓋 ±15°，需要 `VLP16.yaml`；用錯檔案會讓每個仰角偏差三分之一以上。

## Velodyne VLP-32C

| | |
|---|---|
| LiDAR 位址 | `192.168.7.10`（`sensor_ip`），UDP 連接埠 2368 |
| 電腦位址 | `192.168.7.1/24`（`host_ip`） |
| 原始主題、座標系 | `/sensing/lidar/velodyne_points`、`vlp32c` |
| 設定 | `config/VLP32.param.yaml`：600 rpm、`return_mode: Dual`、`min_range` 0.3 m |

感測器在另一個位址時，請更改感測器的位址或 `sensor_ip`。

隨附的 `vlp32c` 校正（yaw -0.2210 rad）由重播推導而非量測；請量測你自己的感測器。

### Velodyne 驅動程式

兩款都使用 Autoware 內建的 Nebula（`nebula_ros`），不需要安裝或建置任何東西。它發佈 `PointXYZIRCAEDT`。

## Blickfeld Cube1

| | |
|---|---|
| LiDAR 位址 | `192.168.26.26`（`host`） |
| 電腦位址 | `192.168.26.1/24` |
| 原始主題、座標系 | `/sensing/lidar/bf_lidar/points_raw`、`cube1` |
| 設定 | `config/cube1.param.yaml` |
| 驅動程式 | `blickfeld_driver`，位於 [`src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5/`]([[ autosdv_src ]]/src/sensor_component/external/ros2_blickfeld_driver_src-v1.5.5) |
| 函式庫 | `./setup.sh --run --only blickfeld`；選擇這個步驟即表示接受該函式庫的授權條款 |

## 主機網路

在 LiDAR 的網路介面上為電腦設定位址並檢查連線：

```bash
sudo ip addr add 172.168.1.100/24 dev eno1     # 你的 LiDAR 所對應的位址
sudo ip link set eno1 up
ping 172.168.1.10
```

重新開機後會消失。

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

`launch/pointcloud_preprocessor.launch.py` 把原始主題轉成位於 `base_link` 的 `/sensing/lidar/concatenated/pointcloud`。兩個參數可把前處理移到 GPU 上：

| 參數 | 預設值 | 階段 |
|---|---|---|
| `pointcloud_backend` | `cpu` | 感測：`cpu` 只轉換點雲；`cuda` 還會裁掉車輛自身、去畸變並濾除環狀離群點 |
| `localization_pointcloud_backend` | `cpu` | NDT 輸入鏈：裁切盒、體素網格、隨機降採樣 |

```bash
just launch "vehicle_id:=car_b pointcloud_backend:=cuda localization_pointcloud_backend:=cuda"
```

- 去畸變需要每點時間，所以 `pointcloud_backend:=cuda` 可搭配 `robin-w`（參閱 [Robin-W 驅動程式](#robin-w-驅動程式)）、`vlp16` 與 `vlp32c`；使用 `cube1` 時，啟動會以錯誤中止。
- 每個 CUDA 階段都必須載入同一個容器 `pointcloud_container`：各階段以只在單一行程內有效的 id 傳遞 GPU 記憶體。因此每個參數涵蓋一整個階段。
- `localization_pointcloud_backend:=cuda` 的姿態品質與 CPU 鏈相同。
- Autoware 1.5.0 沒有獨立的 CUDA 裁切盒與隨機降採樣；AutoSDV 在 [`src/sensing/cuda_pointcloud_filters`](https://github.com/NEWSLabNTU/cuda_pointcloud_filters/tree/6a5687be711121e040096714861809b2511ec9a7) 中加入兩者，並已提交到上游 [autoware_universe#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301)。資料流：[`docs/design/cuda-pipeline-data-flow.md`]([[ autosdv_src ]]/docs/design/cuda-pipeline-data-flow.md)。

**只支援一顆 LiDAR。** 這條鏈接受一個原始主題並以直通節點結尾，因為 Autoware 的串接器會拒絕單一輸入。`sensor_kit_calibration.yaml` 可以存放第二顆 LiDAR 的姿態，但它的點雲不會被合併。

## 2D 掃描輸出

`publish_scan:=true` 從一個環抽取 `LaserScan`，供 `pose_source:=mcl` 使用：

| 參數 | 預設值 | 意義 |
|---|---|---|
| `publish_scan` | `false` | 發佈掃描 |
| `scan_ring` | 無 | 要抽取的環；請用 [`scripts/sensor/inspect_rings.py`]([[ autosdv_src ]]/scripts/sensor/inspect_rings.py) 量測 |
| `scan_input_topic` | `/sensing/lidar/top/pointcloud_raw_ex` | 設為你的 LiDAR 的原始主題 |
| `scan_topic` | `/scan_raw` | 輸出 |

它只在 Velodyne 型號上有意義，因為其環是固定仰角。Robin-W 的 `channel` 是掃描樣式中的位置而非仰角，但沒有機制阻止你在它上面啟用。參閱[定位方法](../localization-methods.md#由-3d-lidar-產生掃描資料)。

## 受限的視野

Robin-W 與 Cube1 只看得到前方的錐形範圍。NDT 在走廊或建築物旁可以運作；穿越空曠地面時，姿態會倚賴 IMU 與輪速，在轉彎時最明顯，建圖時的迴路閉合也較困難。
