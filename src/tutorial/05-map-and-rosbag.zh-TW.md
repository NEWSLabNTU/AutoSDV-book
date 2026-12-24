<!--
Translation Metadata:
- Source file: 05-map-and-rosbag.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 5. 地圖與 Rosbag 資料

你已經用了同樣兩份資料三次。本頁說明它們是什麼。

## 地圖目錄：[`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning)

這個名稱是歷史遺留：這個目錄裝的是**該場地的完整地圖**，三個組件各自從中取用不同的檔案：

```
data/COSS-map-planning/
├── lanelet2_map.osm              590 KB   the road network      → planning
├── pointcloud_map.pcd             78 MB   the 3-D point cloud   → NDT localization
├── occupancy_grid.pgm + .yaml    3.9 MB   the 2-D grid          → MCL localization
├── map_projector_info.yaml                where on Earth this is
├── pointcloud_map_metadata.yaml           how the PCD is tiled
└── autosdv_map.yaml                       provenance
```

這些檔案依序是：道路網（供規劃）、3D 點雲（供 NDT 定位）、2D 網格（供 MCL 定位）、地圖在地球上的位置、PCD 的分塊方式，以及來源資訊。路徑規劃模擬器讀的是 lanelet2 地圖，忽略點雲；NDT 則相反。

### `lanelet2_map.osm`：道路網

車道、它們的邊界、停止線與交通規則，以 OpenStreetMap 的 XML 加上 lanelet2 的擴充表示。節點同時帶有全球座標與本地座標：

```xml
<node id="10300004601" lat="25.0202319785" lon="121.54273096174">
  <tag k="local_x" v="304774.8603999999"/>
  <tag k="local_y" v="2768128.0634000003"/>
  <tag k="ele" v="8.9764"/>
</node>
```

路線規劃就是在這個檔案上跑的。沒有產生路線的 `2D Goal Pose` 是落在所有 lanelet 之外：決定這件事的是地圖，不是規劃器。

### `map_projector_info.yaml`：地圖投影

```yaml
projector_type: TransverseMercator
vertical_datum: WGS84
map_origin:
  latitude: 25.0201
  longitude: 121.5423
  altitude: 25.0
```

它把 `map` 座標系的原點固定在國立臺灣大學的 COSS 場地。你看到的每一個座標，包括植入的姿態 `(-1.839, -8.280)`，都是距離該點的公尺數。GNSS 的經緯度也是靠它才能換算成 map 座標系的公尺。

### `pointcloud_map.pcd`：點雲地圖

78 MB，約 490 萬個點，依 `pointcloud_map_metadata.yaml` 從 `[-150, -150]` 起以 300 m × 300 m 分塊。NDT（Normal Distributions Transform）把它切成體素，對每個體素內的點擬合一個高斯分佈，再找出讓即時掃描在該模型下最可能的姿態。

### `occupancy_grid.pgm` 與 `.yaml`：2D 網格

```yaml
image: occupancy_grid.pgm
resolution: 0.05
origin: [-65.000, -25.000, 0.0]
occupied_thresh: 0.65
free_thresh: 0.196
```

一張像素為 5 公分的灰階影像，由 YAML 放進 map 座標系。只有 `pose_source:=mcl` 會用它，以單一平面的 `LaserScan` 與它匹配。它是從 PCD 切出一個高度帶產生的；選擇高度帶是需要判斷的地方，選錯會產生一張看起來正常、定位卻很差的網格。要為你的場地做一張，參閱[地圖](../guides/maps.md)。

### 地圖驗證

```bash
just map check data/COSS-map-planning cuda_ndt
just map check data/COSS-map-planning mcl
```

這會檢查該方法所需的檔案是否齊備，以及佔據網格是否與 lanelet2 地圖位於**同一個座標系**。座標系錯誤的網格會自信地定位，卻偏移一個固定量。

## COSS Park 錄製資料

```bash
ros2 bag info data/rosbags/outdoor_20251226_153115
```

```
Bag size:   2.8 GiB
Duration:   157.005 s
Start:      Dec 26 2025 15:31:16
Messages:   43538
```

16 個主題。重要的那些：

| 主題 | 型別 | 數量 | 頻率 |
|---|---|---|---|
| `/sensing/lidar/velodyne_points` | `PointCloud2` | 1570 | 10 Hz |
| `/sensing/lidar/velodyne_packets` | `VelodyneScan` | 1571 | 10 Hz |
| `/sensing/camera/zedxm/imu/data` | `Imu` | 15463 | 約 98 Hz |
| `/vehicle/status/steering_status` | `SteeringReport` | 4710 | 約 30 Hz |
| `/vehicle/status/gear_status` | `GearReport` | 4702 | 約 30 Hz |
| `/vehicle/status/velocity_status` | `VelocityReport` | 3134 | 約 20 Hz |
| `/sensing/gnss/ublox/nav_sat_fix` | `NavSatFix` | 627 | 約 4 Hz |

當時的車輛搭載 Velodyne VLP-32C 與 ZED X Mini，被錄下的是後者的 IMU。主題名稱依循 [Autoware 管線與主題名稱](../concepts/autoware-conventions.md)：`/sensing/` 是輸入，`/vehicle/status/` 是車輛回報的內容。

### 缺少的主題

- **沒有 `/tf` 或 `/tf_static`。** 它們由堆疊發佈：感測器套件描述提供 sensor-到-`base_link` 的轉換，定位提供 `map → odom`。因此把這個 bag 重播進一台設定不同的車輛，會使用*那台*車的幾何；bag 並不是自足的。
- **沒有相機影像**；只保留了 ZED 的 IMU 與健康狀態主題。
- `/sensing/gnss/ntrip/rtcm` 有**零**則訊息：當天沒有 RTK 修正。單點定位約有 20 公尺散佈，這在沒有 RTK 的戶外是常態，也是每個 demo 都傳 `use_gnss:=false` 的原因。

### 行駛概況

- **0-116 秒**：停著，感測器運作中
- **116.3 秒**：第一次超過 0.2 m/s 的移動
- **116-157 秒**：41 秒的行駛，最高 1.58 m/s

開頭的靜止期讓定位有一段容易收斂的時間，這也是量測數據要把 `init` 與 `track` 分開的原因。

## 自訂資料

```bash
just bag record     # 錄製戶外感測器主題集合
just bag map my_car # 用 GLIM 從它建立點雲地圖
```

`my_car` 是錄製該檔案時所用的[實例](08-bring-up-sensors.md#步驟-2各車的感測器設定)，它的預設檔告訴 GLIM 要預期哪一種 LiDAR。把點雲變成帶有車道的完整地圖目錄，是[第 11 章](./11-build-the-map.md)的內容。接著對著你自己的地圖重播：

```bash
play_launch launch autosdv_launch logging_simulator.launch.yaml \
  map_path:=/path/to/your/map
```

先用 `just map check` 驗證地圖。更多內容參閱[資料集與 Rosbag](../running/datasets.md)與[地圖](../guides/maps.md)。

**接下來：** [6. play_launch](./06-play-launch.md)，本書使用的啟動執行器。
