<!--
Translation Metadata:
- Source file: maps.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 地圖

每種定位方法消費不同的地圖產物，給錯產物通常會*安靜地*失敗：堆疊定位得很差，而不是拒絕啟動。因此本頁大部分在談建立與檢查。

## 各方法的地圖需求

| `pose_source` | 需要 | 地圖目錄中的檔案 |
|---------------|------|-----------------|
| `cuda_ndt`、`ndt` | 3D 點雲地圖 | `pointcloud_map.pcd` |
| `mcl` | 2D 佔據網格 | `occupancy_grid.yaml` + `occupancy_grid.pgm` |
| 全部 | 供規劃使用的 lanelet2 地圖 | `lanelet2_map.osm` 與投影資訊 |

地圖目錄以 `map_path` 傳入：

```bash
just launch "vehicle_id:=car_b map_path:=data/my_site"
```

### 地圖產物的關係

![地圖檔案之間的關係：SLAM 把一趟錄製的行駛變成 pointcloud_map.pcd；佔據網格是它的一段高度切片，lanelet2_map.osm 則由人描繪在它之上；mcl 匹配網格，ndt 與 cuda_ndt 匹配點雲，規劃依循 lanelet2 地圖](../figures/diagrams/map-artefacts.webp)

點雲就是測繪成果；佔據網格是穿過它的水平切片，lanelet2 地圖則由人畫在它之上。`map_projector_info.yaml` 把目錄中每個檔案綁在同一個座標系：有地理參考的（`TransverseMercator`、`MGRS` 等）或局部的（`Local`）。預設地圖 [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) 包含全部檔案：

```text
data/COSS-map-planning/
├── pointcloud_map.pcd            74.7 MB   the survey
├── pointcloud_map_metadata.yaml            which PCD covers which tile
├── lanelet2_map.osm                        lanes, for planning
├── map_projector_info.yaml                 TransverseMercator @ 25.0201, 121.5423
├── occupancy_grid.pgm / .yaml              derived from the PCD, for mcl
└── autosdv_map.yaml                        provenance, optional
```

## 點雲地圖建立

`pointcloud_map.pcd` 的做法是在 LiDAR 與 IMU 運作時駕車走過場地，再把錄製交給 SLAM 建圖器 GLIM，它會先閉合迴路，再把各次掃描疊起來。[教學 11](../tutorial/11-build-the-map.md) 帶你做出一張地圖；本節是其步驟的參考。這些步驟支援 VLP-16（car A）與 Robin-W（car B 與 C），GLIM 針對以步行速度行駛的室內場地調校。

| 步驟 | 指令 | 寫出 |
|---|---|---|
| 開啟感測器，馬達不動 | `just map stack car_b` | |
| 錄製，在第二個終端機 | `just map record --vehicle-id car_b` | `rosbags/map_<date>_<time>` |
| 點雲 | `just map glim <bag>` | `<bag>_glim/raw_map.pcd` |
| 地圖目錄 | `just map downsample <cloud> <map_dir> --voxel 0.1` | `pointcloud_map.pcd`、`map_projector_info.yaml` |
| 車道 | [Vector Map Builder](../tutorial/vector-map-builder.md)，在瀏覽器中 | `lanelet2_map.osm` |
| 車道檢查 | `just map check-lanelet <map_dir>` | |
| 對著地圖重播 | `just map replay car_b <map_dir> <bag>` | 一份定位報告 |

### 行駛錄製

`just map record` 錄製原始 LiDAR 點雲、ZED 的 IMU、輪速、`/tf` 與 `/tf_static`。駕駛方式決定地圖品質的上限，事後的處理救不回來：

- **從希望成為地圖原點的地方開始**：GLIM 把原點放在起始位置。
- **開始與結束時各靜止 10 s**：GLIM 由此估計重力與 IMU 偏差。
- **慢慢行駛**，不超過 0.8 m/s，並平緩地轉彎。
- **把迴路閉合兩次**，以相近的視角回到看過的地方。
- **盡量避開移動的人與車**；它們會變成拖影。

Ctrl-C 結束錄製並加以檢查；離開場地前請先看結果。`just map check-bag <bag>` 會再檢查一次。一般的錄製也可以用：`just bag record` 保留相同的主題，`just bag map car_b` 對最新的一份執行 GLIM。

!!! warning "Robin-W 的時鐘"

    當車上的 `phc2sys` 服務沒有執行時，每一筆 Robin-W 點雲的時間戳記都會落後 37 s，GLIM 會因此中止。錄製之前請檢查 `systemctl is-active ptp4l phc2sys`：時間戳記事後無法修復。

### 以 GLIM 建立點雲

`glim` 設定步驟（`./setup.sh --run --only glim`）會安裝符合機器 CUDA toolkit 的 GLIM，沒有 NVIDIA GPU 時則安裝 CPU 版本。

```bash
just map glim rosbags/map_20261221_101500
```

它把 `raw_map.pcd`、一份 `glim_report.yaml` 與 GLIM 的日誌寫到 `<bag>_glim/`。選項：`--cpu` 使用 GLIM 的 CPU 模組；`-o DIR` 寫到別處；`--keep-dump` 把 GLIM 自己的結果保留在 `glim_dump/`；`--T-lidar-imu "x y z qx qy qz qw"` 取代錯誤或缺少的 LiDAR 到 IMU 轉換。

輸出中若出現 `WARNING: T_lidar_imu is identity`，表示錄製中沒有 LiDAR 到 IMU 的路徑，地圖是錯的。接著查看點雲：

| 你看到 | 原因 |
|---|---|
| 牆壁重影 | 迴路沒有閉合：重新行駛一次，並在出發點結束 |
| 地板傾斜或彎曲 | LiDAR 到 IMU 的轉換有誤：檢查該車 `sensor_kit_calibration.yaml` 中相機的位置 |
| 表面模糊拖曳 | 行駛太快，或轉彎太急 |

若要修復地圖而不重新行駛，請保留 dump 並在 GLIM 的檢視器中開啟；檢視器可以加入迴路閉合、重新最佳化並匯出 `.ply`（`just map downsample` 也能讀取）：

```bash
just map glim <bag> --keep-dump
ros2 run glim_ros offline_viewer --map_path <bag>_glim/glim_dump
```

請保留 bag 與 dump：`.pcd` 事後無法修正。

### 地圖目錄組裝

```bash
just map downsample <bag>_glim/raw_map.pcd data/my_site --voxel 0.1
```

這會在每個 0.1 m 立方體中保留一個平均後的點並寫出 `pointcloud_map.pcd`；若沒有 `map_projector_info.yaml`，也會寫出一份 `projector_type: Local`。超過 50 MB 時會失敗（`--max-mb`）。較大的體素載入較快，但會平均掉 NDT 匹配的細節。

`map_projector_info.yaml` 宣告目錄中每個檔案的座標系：

- `Local`：以地圖自己的原點為準的公尺座標，適用於室內場地。此時 lanelet2 節點需要 `local_x` 與 `local_y` 標籤（由 `just map check` 驗證），且無法以 GNSS 初始化姿態。
- 有地理參考的，如同 COSS 地圖：

    ```yaml
    projector_type: TransverseMercator
    vertical_datum: WGS84
    map_origin:
      latitude: 25.0201
      longitude: 121.5423
      altitude: 25.0
    ```

`pointcloud_map_metadata.yaml`（`just map check` 需要它）說明哪個檔案涵蓋哪一塊。單一點雲只要寫一格足以容納它的範圍；COSS 地圖的是 300 m 見方，左下角在 (−150, −150)：

```yaml
x_resolution: 300.0
y_resolution: 300.0
pointcloud_map.pcd: [-150, -150]
```

車道由人在 [Vector Map Builder](../tutorial/vector-map-builder.md) 中對著點雲畫出。對於封閉迴圈，檢查並調整速限：

```bash
just map check-lanelet data/my_site                          # 一個封閉的迴圈，速限不超過 10 km/h
just map lanelet-speed data/my_site --corners 4 --straights 8   # km/h；重新啟動堆疊後生效
```

## 地圖驗證

```bash
just map check <map_dir> [pose_source]
just map check data/COSS-map-planning mcl
```

這會驗證該方法所需的產物是否齊備，以及**佔據網格是否位於 lanelet2 地圖的座標系中**：座標系錯誤的網格會乾淨地啟動、自信地定位，卻偏移固定量。`--grid-yaml NAME` 可檢查 `occupancy_grid.yaml` 以外的網格。

### 重播錄製資料

檢驗地圖最好的方法是在它上面定位，不需要車：

```bash
just map replay car_b data/my_site rosbags/map_20261221_101500
```

這個 recipe 以室內定位預設組態與 `pose_source:=ndt` 在這張地圖上啟動記錄重播模擬、設定初始姿態、播放錄製，並報告這趟行駛有多少成功定位、品質如何。最後的 `KEY:=VALUE` 參數會傳給啟動檔，例如 `pose_source:=cuda_ndt`。初始姿態是地圖原點；行駛從別處開始時，請給出起點：`SEED_POSE="x y yaw" just map replay ...`，單位是公尺與弧度。

## 佔據網格產生

MCL 需要網格，而多數場地只有 PCD。

### 由既有的 PCD 地圖產生

```bash
just map grid-from-pcd data/COSS-map-planning
```

**請先不加任何旗標執行**：它會印出點雲的高度分布、估計的地面高度與建議的高度帶，然後拒絕自行猜測，因為錯誤的高度帶會產生看似正常卻定位很差的網格。高度帶應選在：

- **地面之上**，否則每個格子都會是被佔據的；
- **懸空物之下**（樹冠、遮雨棚、天花板），車上的 LiDAR 看不到它們；
- **大致位於掃描平面的高度**，那正是粒子濾波器要比對的對象。

從估計地面稍微往上取 0.3 公尺的帶，是合理的初次嘗試。接著帶著它重新執行：

```bash
just map grid-from-pcd data/COSS-map-planning --z-min 9.1 --z-max 9.4
```

這會寫出 `occupancy_grid.pgm` 與 `occupancy_grid.yaml`，把網格的建立方式記錄在 `autosdv_map.yaml`，並針對 `pose_source:=mcl` 驗證。請查看 `.pgm`：牆面應是連續的線條，開闊地面應是空的。其他旗標：`--resolution`（預設 0.05 公尺/像素）與 `--min-points`，即格子被視為佔據所需的帶內點數。

### 由錄製的行駛資料產生

```bash
just map grid-from-bag <bag> <map_dir>
```

這會以各筆掃描的真實姿態累積 2D 掃描。高度帶相對於掃描平面，所以預設值（−0.15 … 0.15 公尺）通常是對的。

## 相關頁面

- [指令參考](../reference/commands.md#map地圖建立與驗證)：每一個 `just map` recipe
- [NDT 調校](./ndt-tuning.md)：NDT 已經跑在地圖上之後
- 儲存庫中的 [`docs/design/map-handling-per-localization-method.md`]([[ autosdv_src ]]/docs/design/map-handling-per-localization-method.md)
