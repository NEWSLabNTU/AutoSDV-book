<!--
Translation Metadata:
- Source file: datasets.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 資料集與 Rosbag

你可以重播的錄製資料、如何取得它們，以及你自己的錄製包含什麼。

## COSS Park 測試 bag

| | |
|---|---|
| 路徑 | `data/rosbags/outdoor_20251226_153115` |
| 內容 | 在 COSS Park 的 157 s：停著 115.7 s，接著是 41 s、最高 1.58 m/s 的行駛 |
| 大小 | 下載 1.6 GiB，解壓縮後 2.8 GiB，過程中約需 4.4 GiB |
| 地圖 | [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning)，在儲存庫中 |

```bash
just coss download-rosbag
```

這個 recipe 會驗證錄製資料的 SHA-256。如果錄製資料已經存在，它會檢查後結束。如果缺少 `synology-dl`，它會用 `cargo` 安裝，所以必須有 Rust。`just demo run` 會自行取得這份錄製。

## 室內賽道行駛

| | |
|---|---|
| 路徑 | 解壓後為 `data/indoor-course-run/{bag,map}` |
| 內容 | 車 B 在室內的 175 秒：自動駕駛一圈，Robin-W 光達，對點雲地圖做 NDT 定位 |
| 大小 | [下載 2.2 GB](https://newslabn.csie.ntu.edu.tw/drive/d/s/1BDtpPxXF1ip7p5nZlx6GtjzycYBrDFW/_-fuQFgrZUE1Leodd-a6N5X6SWo-X0eA-jbFAIkSawQ0)，解壓後 2.9 GB |
| 地圖 | 在壓縮檔內：點雲與 lanelet2 |

校驗碼、在模擬器中跑這條賽道的方法與回放指令見[15. 整合測試：完整賽道](../tutorial/15-integration-test.md)。

## Leo Drive Bus-ODD 資料集

一份 Autoware Foundation 的資料集，含有相機串流。工具在 [`scripts/leodrive-bus-launch`](https://github.com/jerry73204/leodrive-bus-launch/tree/02f76abfbf6f1ae698ebe4c47c06f6d0a63aa671) 子模組中。

| 感測器 | 型號 | 數量 |
|--------|-------|-------|
| LiDAR | Velodyne VLP16 | 1（前） |
| LiDAR | Velodyne VLP32C | 2（左、右） |
| 相機 | Lucid Vision Triton 5.4 MP | 3 |
| GNSS/INS | Applanix POS LV 120 | 1 |

```bash
cd scripts/leodrive-bus-launch
just setup          # Python 工具、訊息套件、下載（約 10.9 GB）、轉換
just play data/all-sensors-bag1_migrated
```

這項轉換會把 bag 從 `autoware_auto_*` 訊息型別改寫為 Autoware 1.5.0 的 `autoware_*` 型別。請播放 `_migrated` 的 bag。

## 你的錄製

```bash
just bag record                 # 存到 rosbags/outdoor_<date>_<time>
just bag play                   # 最新的 rosbags/outdoor_*，加上 --clock
just bag map car_b              # 由最新的錄製產生 GLIM 點雲地圖
```

`just bag record` 錄製 [`scripts/rosbag/outdoor_topics.txt`]([[ autosdv_src ]]/scripts/rosbag/outdoor_topics.txt) 中的主題，另加 `/clock`：

| 群組 | 主題 |
|---|---|
| LiDAR，驅動程式發佈的原樣 | `/sensing/lidar/iv_points`、`/sensing/lidar/velodyne_points`、`/sensing/lidar/velodyne_packets` |
| 轉換 | `/tf_static`、`/tf` |
| ZED | `/sensing/camera/zedxm/imu/data`、關節狀態、狀態、描述 |
| GNSS | u-blox 的定位解、速度與 NMEA 主題、`/sensing/gnss/ntrip/rtcm` |
| 車輛 | `/vehicle/status/*`、`/vehicle/engage`、`/vehicle/doors/status` |

沒有人發佈的主題不會出現在 bag 中。相機影像與 `/sensing/lidar/concatenated/pointcloud` 不會被錄製：記錄重播模擬會由原始點雲計算出串接後的點雲。

### 在記錄重播模擬中重播

一份錄製需要有原始 LiDAR 點雲、IMU、`/vehicle/status/velocity_status` 與 `/tf_static`。請指名錄製它的車、該車的感測器組合，以及你的地圖：

```bash
just map check /path/to/your/map cuda_ndt
play_launch launch autosdv_launch logging_simulator.launch.yaml \
  vehicle_id:=car_b sensor_suite:=robin_zed map_path:=/path/to/your/map
```

- 播放時加上 `--clock`。模擬在模擬時間上執行，沒有時鐘時什麼都不會發生，也不會出現錯誤。
- 排除 `/tf`，使用 `ros2 bag play <bag> --clock --topics <topic> ...`：它還含有錄製時堆疊自己的 `map` 到 `base_link` 轉換。`just bag play` 不會排除它。
- 重播沒有任何動靜時，檢查 `ros2 bag info <bag>`。

對於以 GLIM 製作的室內地圖，`just map replay car_b <map_dir> <bag>` 會完成以上全部：它以室內預設組態啟動堆疊、排除 `/tf`、設定初始姿態、錄製定位輸出，並印出報告。參閱[重播錄製資料](../guides/maps.md#重播錄製資料)。

[地圖與 Rosbag 資料](../tutorial/05-map-and-rosbag.md)說明 bag 的一般知識，[地圖](../guides/maps.md)則說明如何製作地圖。
