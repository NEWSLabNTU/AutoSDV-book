<!--
Translation Metadata:
- Source file: maps.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 地圖

不同的定位方法消費不同的地圖產物。給錯產物通常會*安靜地*失敗（它會定位得很差，
而不是拒絕啟動），這就是為什麼本頁大部分在談檢查。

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

它們並不是三個各自獨立、要用三種獨立方式取得的東西。其中一個是實地測繪出來的，
另外兩個則建立在它之上：

![地圖檔案之間的關係：SLAM 把一趟錄製的行駛變成 pointcloud_map.pcd；佔據網格是它的一段高度切片，lanelet2_map.osm 則由人描繪在它之上；mcl 匹配網格，ndt 與 cuda_ndt 匹配點雲，規劃依循 lanelet2 地圖](../figures/diagrams/map-artefacts.webp)

點雲就是那份測繪成果。佔據網格是穿過它的一個水平切片，這也是為什麼下面的
[產生佔據網格](#佔據網格產生)是從 PCD 開始的。lanelet2 地圖則是由人決定車道與
停止線在哪裡，在點雲之上畫出來的，而 `map_projector_info.yaml` 是把這些檔案綁在
同一個座標系上的東西：可以是有地理參考的（`TransverseMercator`、`MGRS` 等），也
可以是局部的（`Local`），但整個目錄裡的每個檔案都必須是同一個。

這也是為什麼一個目錄裝的東西比它的名字所暗示的還多。
[`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) 聽起來像是一張規劃用地圖，但它四樣都有：

```text
data/COSS-map-planning/
├── pointcloud_map.pcd            74.7 MB   測繪成果
├── pointcloud_map_metadata.yaml            哪個 PCD 覆蓋哪一塊
├── lanelet2_map.osm                        車道，供規劃使用
├── map_projector_info.yaml                 TransverseMercator @ 25.0201, 121.5423
├── occupancy_grid.pgm / .yaml              由 PCD 衍生，供 mcl 使用
└── autosdv_map.yaml                        來源紀錄，選配
```

所以一個場地只測繪一次，各個 `pose_source` 所需的產物都由那一份測繪成果產生。

## 點雲地圖建立

`pointcloud_map.pcd` 是其他一切所依賴的輸入。它的做法是：在 LiDAR 與 IMU 運作的情況下駕車走過場地，再把錄製資料交給 SLAM 建圖器 GLIM。建圖器估計軌跡，在路線重訪自身之處閉合迴路，然後才把各次掃描疊成一片一致的點雲。直接用里程計姿態堆疊掃描是行不通的：漂移會以牆壁重影的形式顯現。

[教學 11](../tutorial/11-build-the-map.md) 會帶你從行駛到畫好車道，完整做出一張地圖。本節是其中各步驟的參考。這些步驟支援 VLP-16（car A）與 Robin-W（car B 與 C），GLIM 的設定則針對以步行速度行駛的室內場地調校。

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

`just map record` 錄製原始 LiDAR 點雲、ZED 的 IMU、輪速與座標轉換。除了 `/tf_static`，它也需要 `/tf`：ZED 只在 `/tf` 上發佈它的 IMU 位置，少了它，GLIM 會假設 IMU 與 LiDAR 在同一個位置。

你怎麼駕駛，決定了這張地圖最好能到什麼程度，事後的處理救不回來：

- **從你希望成為地圖原點的地方開始。** GLIM 把原點放在錄製開始時車輛的位置。
- **開始與結束時各靜止 10 s。** GLIM 由這幾秒估計重力與 IMU 的偏差。
- **慢慢行駛**，不超過 0.8 m/s，並平緩地轉彎。
- **把迴路閉合兩次**，以相近的視角回到看過的地方。一條從不重訪自身的路線無法修正。
- **盡量避開移動的人與車。** 它們會在點雲中變成拖影。

按下 Ctrl-C 會結束錄製並檢查它：主題、IMU 頻率、座標轉換、時間長度、速度與靜止時段。離開場地之前請先看結果。`just map check-bag <bag>` 會再檢查一次。

一般的錄製也可以用：`just bag record` 保留相同的 LiDAR、IMU 與座標轉換主題，而 `just bag map car_b` 會對最新的一份執行 GLIM。

!!! warning "Robin-W 的時鐘"

    Robin-W 以車輛透過 PTP 提供的時鐘為點雲加上時間戳記。當 `phc2sys` 服務沒有執行時，每一筆點雲都會落後 37 s，GLIM 會因此中止。錄製之前請檢查 `systemctl is-active ptp4l phc2sys`：時間戳記已寫進 bag，無法修復。

### 以 GLIM 建立點雲

`glim` 設定步驟會安裝 GLIM（`./setup.sh --run --only glim`）：選用符合機器上 CUDA toolkit 的版本，沒有 NVIDIA GPU 時則安裝 CPU 版本。

```bash
just map glim rosbags/map_20261221_101500
```

| 寫到 `<bag>_glim/` | 內容 |
|---|---|
| `raw_map.pcd` | 含有強度的地圖，位於 GLIM 的座標系 |
| `glim_report.yaml` | 輸入、LiDAR 到 IMU 的轉換及其來源、耗時、大小 |
| `glim_config/`、`glim_run.log` | 實際使用的設定，以及 GLIM 的輸出 |

選項：`--cpu` 使用 GLIM 的 CPU 模組；`-o DIR` 寫到別處；`--keep-dump` 把 GLIM 自己的結果保留在 `glim_dump/`；`--T-lidar-imu "x y z qx qy qz qw"` 取代錯誤或缺少的轉換。

請看它印出的 `T_lidar_imu` 那一行。`WARNING: T_lidar_imu is identity` 表示錄製資料中沒有從 LiDAR 到 IMU 的路徑，地圖是錯的。接著在檢視器中查看點雲：

| 你看到 | 原因 |
|---|---|
| 牆壁重影 | 迴路沒有閉合：重新行駛一次，並在出發點結束 |
| 地板傾斜或彎曲 | LiDAR 到 IMU 的轉換有誤：檢查該車 `sensor_kit_calibration.yaml` 中相機的位置 |
| 表面模糊拖曳 | 行駛太快，或轉彎太急 |

若要以手動方式修復地圖而不重新行駛，請保留 dump 並在 GLIM 的檢視器中開啟它。檢視器可以加入迴路閉合、重新最佳化，並匯出 `.ply`：

```bash
just map glim <bag> --keep-dump
ros2 run glim_ros offline_viewer --map_path <bag>_glim/glim_dump
```

`just map downsample` 也能讀取那個 `.ply`。

### 錄製資料與建圖器輸出的保存

請保留 bag，而不是只留地圖。它是唯一能以其他設定重新處理的產物。GLIM 的 dump 仍然可以修正並重新最佳化。`.pcd` 則不行：它只是一份點的清單，幾個月後才在裡面發現接縫，就代表得再跑一趟場地。

### 地圖目錄組裝

```bash
just map downsample <bag>_glim/raw_map.pcd data/my_site --voxel 0.1
```

這會在每個 0.1 m 的立方體中保留一個平均後的點，並寫出 `pointcloud_map.pcd`；如果沒有 `map_projector_info.yaml`，也會寫出一份內容為 `projector_type: Local` 的檔案。結果超過 50 MB 時它會失敗（`--max-mb`）。較大的體素載入較快，但會把 NDT 用來匹配的細節平均掉。

`map_projector_info.yaml` 宣告目錄中每個檔案所用的座標系：

- `Local`：以地圖自己的原點為準的公尺座標，適用於室內場地。此時 lanelet2 地圖的節點必須帶有 `local_x` 與 `local_y` 標籤（`just map check` 會驗證），而且無法用 GNSS 初始化姿態。
- 有地理參考的，如同 COSS 地圖：

    ```yaml
    projector_type: TransverseMercator
    vertical_datum: WGS84
    map_origin:
      latitude: 25.0201
      longitude: 121.5423
      altitude: 25.0
    ```

`pointcloud_map_metadata.yaml` 說明哪個檔案涵蓋哪一塊。`just map check` 需要它。對於單一點雲，寫一格大到足以容納它的範圍即可。COSS 地圖的是 300 m 見方，左下角在 (−150, −150)：

```yaml
x_resolution: 300.0
y_resolution: 300.0
pointcloud_map.pcd: [-150, -150]
```

車道是在 [Vector Map Builder](../tutorial/vector-map-builder.md) 中，由人對著點雲畫出來的。對於封閉的迴圈，用以下指令檢查並調整速限：

```bash
just map check-lanelet data/my_site                          # 一個封閉的迴圈，速限不超過 10 km/h
just map lanelet-speed data/my_site --corners 4 --straights 8   # km/h；重新啟動堆疊後生效
```

## 地圖驗證

```bash
just map check <map_dir> [pose_source]
just map check data/COSS-map-planning cuda_ndt
just map check data/COSS-map-planning mcl
```

這會驗證指定方法所需的產物是否齊備，以及（這工具存在的理由）**佔據網格是否
位於 lanelet2 地圖的座標系中**。建在錯誤座標系的網格會產生一個乾淨啟動、自信
定位、卻整體偏移一個固定量的系統。這類失敗曾耗掉數天；這項檢查只要一秒。

額外的旗標會直接傳遞下去，例如用 `--grid-yaml NAME` 檢查
`occupancy_grid.yaml` 以外的網格變體。

### 重播錄製資料

檢驗地圖最好的方法，就是在它上面定位。不需要車：

```bash
just map replay car_b data/my_site rosbags/map_20261221_101500
```

這個 recipe 會以室內定位預設組態與 `pose_source:=ndt` 在這張地圖上啟動記錄重播模擬、設定初始姿態、播放錄製資料，並印出一份報告，說明這趟行駛有多少時間成功定位、品質如何。最後的 `KEY:=VALUE` 參數會傳給啟動檔，例如 `pose_source:=cuda_ndt`。

初始姿態是地圖的原點，對建圖用的那份錄製來說是正確的。如果行駛從別處開始，請給出它的起點：`SEED_POSE="x y yaw" just map replay ...`，單位是公尺與弧度。

## 佔據網格產生

MCL 需要網格，而多數場地只有 PCD。有兩種取得方式。

### 由既有的 PCD 地圖產生

```bash
just map grid-from-pcd data/COSS-map-planning
```

**請先不加任何旗標執行一次。** 它會印出點雲的高度分布、估計的地面高度與建議的
高度帶，然後就拒絕自行猜測，因為 z 帶是唯一需要你判斷的地方，而且它不寬容。
錯誤的高度帶會產生一個看起來正常、卻定位很差的網格，而不是一個錯誤訊息。

接著帶著高度帶重新執行：

```bash
just map grid-from-pcd data/COSS-map-planning --z-min 9.1 --z-max 9.4
```

這會寫出 `occupancy_grid.pgm` 與 `occupancy_grid.yaml`，把網格的建立方式記錄在
`autosdv_map.yaml` 中，並針對 `pose_source:=mcl` 驗證結果。

其他旗標：`--resolution`（預設 0.05 公尺/像素）與 `--min-points`，即一個格子要
被視為被佔據時、該高度帶內所需的點數。

### 由錄製的行駛資料產生

```bash
just map grid-from-bag <bag> <map_dir>
```

以各筆掃描的真實姿態累積 2D 掃描。這裡的高度帶是相對於*掃描平面*而非場地地面，
所以它的預設值（−0.15 … 0.15 公尺）是有意義的，而且通常就是對的。

兩種方式都會把來源資訊記錄在 `autosdv_map.yaml`，因此任何一張網格都能追溯它是
怎麼做出來的。

## Z 帶選擇

這個高度帶是穿過點雲的一個水平切片。你會希望它：

- **在地面之上**，否則每個格子都會是被佔據的
- **在懸空物之下**（樹冠、遮雨棚、天花板），否則你會把車上 LiDAR 看不到的東西畫進
  地圖
- **大致位於掃描平面將處的高度**，因為那正是粒子濾波器要比對的對象

從估計地面高度稍微往上、取 0.3 公尺的帶，是個合理的初次嘗試。接著看看那張
`.pgm`：牆面與建築立面應該是連續的線條，開闊地面應該是空的。

## 預設地圖

`data/COSS-map-planning`，即 COSS Park 地圖，是 `map_path` 的預設值，也是
[模擬指南](../tutorial/02-planning-simulation.md)所使用的地圖。

## 相關頁面

- [定位方法](./localization-methods.md)
- [指令參考](../reference/commands.md)：每一個 `just map` recipe
- [NDT 調校](./ndt-tuning.md)：在地圖已經存在、NDT 已經跑在上面之後
- 儲存庫中的 [`docs/design/map-handling-per-localization-method.md`]([[ autosdv_src ]]/docs/design/map-handling-per-localization-method.md)
