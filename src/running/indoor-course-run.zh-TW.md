<!--
Translation Metadata:
- Source file: indoor-course-run.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 室內賽道行駛

車 B 自行駕駛通過一條室內賽道：一次啟動完成所有任務，最高速度 3.7 m/s。本頁後半提供同一條賽道的
錄製資料與地圖，讓你自己回放。

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video controls muted playsinline preload="metadata"
         poster="../../../figures/indoor-course-run/indoor-course-run.jpg"
         style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/indoor-course-run/indoor-course-run.webm" type="video/webm">
  </video>
  <figcaption>完整的一次通過，2 分 8 秒，由一位跟著車走的人拍攝。由 2026 年臺大軟體定義車輛課程第 3 組錄製，經其同意公開。</figcaption>
</figure>

## 車做了什麼

所用的堆疊就是 `just launch vehicle_id:=car_b` 啟動的那一套：Robin-W 光達與 ZED X Mini
的 IMU、對點雲地圖做 NDT 定位、Autoware 在 lanelet2 路線上規劃，以及車自己的車輛介面。整段賽道
只啟動一次自動模式——自動行駛 118 秒，途中沒有人碰車。

![行駛路徑疊在點雲地圖上，依輪速著色](../figures/indoor-course-run/indoor-course-run-path.png)

路線上有四項任務：

| | 任務 | 結果 |
|---|---|---|
| 1 | **停車** | 從 0.69 m/s 以 0.89 m/s² 減速，停進停車格，等待 3.9 秒後繼續 |
| 2 | **迴轉** | 在 4 × 4 m 的範圍內 11.3 秒完成迴轉 |
| 3 | **障礙物** | 路線上一個箱子：在前方 2.05 m 停下，等待 3.8 秒，接著向旁偏移 0.34 m 繞過 |
| 4 | **加速段** | 23 m 直線，平均 1.56 m/s、最高 **3.66 m/s**，終點受控停下 |

## 自己回放一次

可下載的是同一條賽道上的另一次行駛，由同一門課的第 1 組錄製，同樣經其同意公開：一次啟動 162 秒、
同樣四項任務、最高 2.7 m/s。拿它來回放，是因為它的地圖完整——點雲與 lanelet2 都有——而且 NDT 在
這份地圖上整圈都維持住位姿。

### 這份錄製

在車上錄製的 175 秒 rosbag2（SQLite，2.9 GB）。內含回放所需的感測器輸入，以及堆疊自己的輸出，
因此不必重跑任何東西就能回放或繪圖：

| | 主題 |
|---|---|
| 感測器 | `/sensing/lidar/iv_points`（Robin-W，10 Hz）、`/sensing/imu/imu_data`、`/sensing/camera/zedxm/imu/data`、`/sensing/vehicle_velocity_converter/twist_with_covariance` |
| 車輛 | `/vehicle/status/velocity_status`、`/vehicle/status/steering_status`、`/control/command/control_cmd` |
| 定位 | `/localization/kinematic_state`、NDT 位姿、迭代次數、transform probability 與 NVTL |
| 規劃 | `/planning/scenario_planning/trajectory`、路線、速度與轉向因子、`/planning/scenario_planning/max_velocity` |
| 感知 | `/perception/object_recognition/objects` |
| 地圖 | `/map/pointcloud_map`（latched，一次） |

地圖是一個資料夾，採用每份 AutoSDV 地圖共用的配置：`pointcloud_map.pcd`（28.8 萬點）、
`pointcloud_map_metadata.yaml`、`lanelet2_map.osm`（99.4 m 的環線）與 `map_projector_info.yaml`
（本地投影，不用 GNSS）。

### 下載

一個壓縮檔同時包含兩者，路徑為 `indoor-course-run/bag` 與 `indoor-course-run/map`：
[`indoor-course-run.tar.zst`](https://newslabn.csie.ntu.edu.tw/drive/d/s/1BDtpPxXF1ip7p5nZlx6GtjzycYBrDFW/_-fuQFgrZUE1Leodd-a6N5X6SWo-X0eA-jbFAIkSawQ0)——2.2 GB，解壓後 2.9 GB。

```bash
cd ~/AutoSDV/data
# 將 indoor-course-run.tar.zst 下載到這裡之後：
echo "6a0a7f7855da193599821672c740c39aca4f9ff99d6022684b81696ef3318743  indoor-course-run.tar.zst" | sha256sum -c
tar -I zstd -xf indoor-course-run.tar.zst
```

### 回放

回放會在這份地圖上以室內定位設定執行 logging simulation，餵入 bag 的感測器主題，把初始位姿設在
地圖原點（也就是一圈的起點），並在 bag 結束時寫出定位報告：

```bash
just map replay car_b data/indoor-course-run/map data/indoor-course-run/bag
```

需要幾分鐘：地圖先穩定 25 秒，接著 bag 以實際速度播放。良好的回放長這樣——這是在 amd64 工作站上
以 `pose_source:=ndt` 跑的結果：

```
Localization: data/indoor-course-run/bag_replay_<stamp>
  duration_s         160.0
  localized_share    1.0
  nvtl_median        3.101
  nvtl_min           1.938
  nvtl_gate          2.0
  scan_to_map        {'scans': 289, 'median_m': 0.1759, 'p90_m': 0.3335, 'points_on_map': 1.0}
```

NDT 整圈都維持住位姿，掃描點與地圖表面的距離中位數在 0.18 m 以內。NVTL 最小值曾短暫略低於 2.0
的門檻，隨即自行恢復。

設 `RVIZ=false` 可無畫面執行，`KEEP_UP=true` 則讓堆疊在結束後繼續運行。報告中各數值的意義見
[定位診斷](../guides/localization-diagnostics.md)。

## 相關

- [13. 路線規劃與自動駕駛](../tutorial/13-ndt-lap.md)一步步建立這樣的一圈
- [14. 障礙物偵測與停車](../tutorial/14-stop-for-an-obstacle.md)說明障礙物任務
- [COSS 公園場景](coss-park-scenario.md)以同樣方式回放一段戶外行駛
