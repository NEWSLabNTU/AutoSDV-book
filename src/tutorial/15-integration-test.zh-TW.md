<!--
Translation Metadata:
- Source file: 15-integration-test.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 15. 整合測試：完整賽道

不用車，從頭到尾跑完一條四階段賽道：停車、迴轉、障礙物與加速段，全部在
[RC 模擬器](../guides/rc-simulator.md)中一次啟動完成，用的是一條真實賽道的地圖。接著重播真車在
同一條賽道上的錄製。每個階段都附上讓它通過的設定。

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video controls muted playsinline preload="metadata"
         poster="../../../figures/course-run/indoor-course-run.jpg"
         style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/course-run/indoor-course-run.webm" type="video/webm">
  </video>
  <figcaption>目標：一台 Robin-W 車在這條賽道上，一次自動駕駛 118 秒完成全部四個階段，最高 3.66 m/s。由 2026 年臺大軟體定義車輛課程第 3 組錄製，經其同意公開。</figcaption>
</figure>

## 你需要的東西

一份 AutoSDV 建置（第 1 章），以及這條賽道：地圖，加上同一門課第 1 組真車跑一圈的錄製，同樣經其
同意公開。
[`indoor-course-run.tar.zst`](https://newslabn.csie.ntu.edu.tw/drive/d/s/1BDtpPxXF1ip7p5nZlx6GtjzycYBrDFW/_-fuQFgrZUE1Leodd-a6N5X6SWo-X0eA-jbFAIkSawQ0)，
2.2 GB：

```bash
cd ~/AutoSDV/data
# 將 indoor-course-run.tar.zst 下載到這裡之後：
echo "aa253d769a7fa19cba769a469e48f7c9928ca34aa88e131e618a7c7e1596fdd5  indoor-course-run.tar.zst" | sha256sum -c
tar -I zstd -xf indoor-course-run.tar.zst      # data/indoor-course-run/{map,bag}
```

## 這條賽道

點雲是測繪成果（第 11 章）；畫在它上面的 lanelet2 地圖就是賽道。它是一條由 14 個 lanelet 組成、
約 100 m 的開放路線，不是環線：

![這條賽道的 lanelet2 地圖疊在點雲上：lanelet 依速度限制著色（2、3、3.6 與 10.8 km/h），停車格與其停止線、第二條停止線、迴轉圓弧、直線上的箱子、加速段的減速丘與高速 lanelet、起點與終點](../figures/course-run/course-lanelet2.webp)

![真車的一圈疊在點雲地圖上，依速度著色：起點、停車、迴轉、障礙物停車，以及 2.7 m/s 的加速段](../figures/course-run/course-pointcloud-lap.webp)

| | 階段 | 畫法 | 通過條件 |
|---|---|---|---|
| 1 | 停車 | 車道穿過一個停車格（lanelet 677），出口處有一條停止線 | 車子減速，停在停車格內、偏離車道右側 0.4 m 以上，等待 2 秒以上，再繼續行駛 |
| 2 | 迴轉 | 一個 0.5 m 寬、2 km/h 的迴轉圓弧（729） | 車子在 4 × 4 m 的範圍內迴轉 |
| 3 | 障礙物 | 不畫：由你在 lanelet 773 上放一個箱子 | 車子在它前方停下，或繞過它，且不碰觸 |
| 4 | 加速 | 一段慢速減速丘（339，3.6 km/h），接著一段高速直線（380） | 平均 1 m/s 以上，最高可達 3 m/s，然後受控停車 |

## 步驟 1：基準行駛

啟動模擬器並開啟物件辨識，讓放置的箱子能到達規劃：

```bash
just sim rc map:=$PWD/data/indoor-course-run/map enable_object_recognition:=true
```

在第二個終端機中，等網頁介面顯示 *Startup complete* 後，把車子放到起點（模擬器生成時車頭朝 +x；
賽道從起點往西出發），把唯一的終點設在高速直線的末端，放置箱子，然後啟動自動駕駛：

```bash
ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization \
  "{pose: [{header: {frame_id: map}, pose: {pose: {position: {x: 0.55, y: 0.16, z: 0.0}, orientation: {z: 0.9997, w: 0.0262}}}}]}"
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute "{}"
ros2 service call /api/routing/set_route_points autoware_adapi_v1_msgs/srv/SetRoutePoints \
  "{header: {frame_id: map}, option: {allow_goal_modification: false},
    goal: {position: {x: 6.38, y: 24.87, z: 0.0}, orientation: {z: -0.0872, w: 0.9962}}, waypoints: []}"
ros2 topic pub --once -w 0 /simulation/dummy_perception_publisher/object_info tier4_simulation_msgs/msg/DummyObject \
  "{header: {frame_id: map}, id: {uuid: [1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]},
    initial_state: {pose_covariance: {pose: {position: {x: -20.84, y: 14.07, z: 0.15}, orientation: {z: 0.682, w: 0.7314}}}},
    classification: {label: 0, probability: 1.0}, shape: {type: 0, dimensions: {x: 0.3, y: 0.3, z: 0.3}},
    max_velocity: 0.0, min_velocity: 0.0, action: 0}"
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"
```

車子在箱子前停下後（約第 90 秒），把箱子移走，車子會自行繼續行駛：

```bash
ros2 topic pub --once -w 0 /simulation/dummy_perception_publisher/object_info tier4_simulation_msgs/msg/DummyObject \
  "{header: {frame_id: map}, id: {uuid: [1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]}, action: 2}"
```

在 RViz 中做法相同：在起點用 **2D Pose Estimate** 往西拖曳，在直線末端用 **2D Goal Pose**，再從工具列
在 lanelet 773 上放一個虛擬物件（虛擬車輛或行人會套用其類別的裕度，而不是箱子的）。

以出廠設定，車子一次跑完每個階段，耗時兩分多鐘，但在停車線只等 1 秒，最高只到 2.91 m/s，不到
3 m/s。參數檔在啟動時讀取：以下每次編輯後，請重新啟動 `just sim rc`。

## 步驟 2：各階段設定

### 停車：在停止線等待

停車格是車道的一部分，所以路線會穿過它；停止線讓 Autoware 的 `stop_line` 模組把車子停在**車頭壓線**
的位置，停住，然後繼續行駛，不需要會中斷自動駕駛的第二個終點。在
[`src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/stop_line.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/stop_line.param.yaml)
中加長停留時間：

| 鍵 | 出廠值 | 賽道值 |
|---|---|---|
| `stop_line.stop_duration_sec` | 1.0 | 3.0 |

量測結果：車子停在偏離車道右側 1.0-1.1 m 處，等待 3.0 秒，煞車約 1.1 m/s²。秘訣：

- 把停止線畫在你希望**車頭**停的位置：`base_link` 會停在線前約 0.6 m。
- 第二條停止線（lanelet 709）會多造成一次 3 秒停車；不需要的話就刪掉它的 regulatory element。

### 迴轉：重新取樣中心線

這台車最小轉彎半徑是 0.88 m（軸距 0.319 m 除以 20° 轉向極限的正切）；迴轉圓弧最緊處約 0.77 m。地圖
載入器每隔 `center_line_resolution` 公尺重新取樣每個 lanelet 的中心線，而在出廠的 5 m 下，它把 8.3 m
的迴轉圓弧變成幾段弦：規劃出的路徑切過彎角，車身最多偏出 lanelet 0.62 m，而且沒有任何警告。在
[`src/launcher/autosdv_launch/config/map/lanelet2_map_loader.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/map/lanelet2_map_loader.param.yaml) 中：

| 鍵 | 出廠值 | 賽道值 |
|---|---|---|
| `lanelet2_map_loader.ros__parameters.center_line_resolution` | 5.0 | 0.5 |

啟動檔以 `<let>` 設定這個檔案，所以沒有啟動參數能覆寫它：請直接編輯檔案。在 0.5 下的量測結果：車身
維持在迴轉圓弧 0.15 m 以內，以圓弧的 2 km/h 迴轉耗時 18-19 秒，車子的投影範圍佔 4 m 區域中的
2.6-3.1 m。秘訣：

- 把迴轉圓弧的中心線半徑畫在 0.9 m 以上。這條賽道上最快的真車迴轉是 11.3 秒，用的是 1.2 m、1 m/s。
- 改在 lanelet2 地圖中明確畫出 `centerline` 也會被採用（同一個檔案中的 `use_waypoints: true`）。

### 障礙物：停車裕度，或繞過

出廠的停車設定讓車頭停在距箱子 5 m 處（
[`src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop.param.yaml)
中的 `stop_planning.stop_margin`）。這就是箱子要放在 20 m 直線第 10 m 處的原因。適合 1:10 車子的裕度：

| 鍵 | 出廠值 | 賽道值 |
|---|---|---|
| `stop_planning.stop_margin` | 5.0 | 1.0 |
| `stop_planning.terminal_stop_margin` | 3.0 | 0.5 |
| `stop_planning.min_behavior_stop_margin` | 3.0 | 0.5 |

量測結果：車頭停在距箱子 0.86 m 處，最後 0.45 m 是緩慢前移。在真車上，自動緊急煞車
（`longitudinal_offset_margin` 1.0）限制了這個值能降到多低。

若要改為**繞過**箱子，使用[規劃秘訣](../guides/customizing/planning-recipes.md)中的避讓設定，再加上
[`src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml)
中的一個鍵：

| 鍵 | 出廠值 | 賽道值 |
|---|---|---|
| `resample_interval_for_output` | 4.0 | 0.5 |

少了它，避讓路徑在蜿蜒的停車路段每 4 m 才取樣一次，規劃驗證器拒絕它（「yaw angle varies too fast」），
車子在停車線之後以緊急停車收場。加上它之後，一個偏離中心左側 0.2 m 的箱子可以 0.09 m 的間隙繞過，
比車子的定位誤差還小：在真車上，請停車而不要繞過。

### 加速：lanelet 速度限制

加速段就是兩個 lanelet 速度限制：減速丘（339）3.6 km/h，接著高速直線（380），而它末端的終點提供
減速。出廠的 10.8 km/h（剛好 3.0 m/s）下，17.5 m 的直線太短而達不到：最高 2.91 m/s。在
`lanelet2_map.osm` 中或用 Vector Map Builder 把 lanelet 380 的 `speed_limit` 設為 12：以車子本身
1.0 m/s² 的加速度限制，最高變成 3.15 m/s。

在真車上有兩道上限會先起作用，而模擬器兩者都沒有：

- [整體速度限制](../guides/customizing/planning-recipes.md#速度層級)會拒絕任何高於 10 km/h
  （2.78 m/s）的值。若要超過，以 `use_speed_limit:=false` 啟動，此時只剩 lanelet 速度限制約束車子。
- 車子的馬達遠比模擬器的弱：這條賽道上的真車在 10-12 km/h 下達到 2.5-2.7 m/s。把模擬器的最高速
  當作上限來看。

## 步驟 3：完整賽道行駛

停車、迴轉與加速的修改一起套用，障礙物維持出廠裕度，一個終點、一次啟動，以真實賽道所用的同一套
評分量測：

| | 模擬器 | 真車，第 1 組 |
|---|---|---|
| 自動駕駛 | 135 秒，一次啟動 | 162 秒，一次啟動 |
| 停車 | 偏離車道右側 0.99 m，等待 3.0 秒 | 停在停車格內，等待 3.7 秒 |
| 迴轉 | 18.2 秒，寬 2.6 m | 17.1 秒 |
| 障礙物 | 停在距箱子中心 5.6 m 處，出廠裕度 | 停在距箱子 2.0 m 處 |
| 加速 | 最高 3.16 m/s | 最高 2.72 m/s |
| 分數 | 75 / 75 | 73.9 / 75 |

`just map check-lanelet` 會判定這份地圖不通過，而兩個原因都在預期之中：它檢查封閉環線（這條賽道是
開放的），以及 10 km/h 以下的速度限制（380 是 10.8）。

## 步驟 4：重播真實錄製

錄製把模擬器略過的感測與定位放回來：真車的 LiDAR、IMU 與輪速，對著同一份點雲地圖重播。第一個參數指定重播使用哪個實例的感測器組合與校正。`sim` 適合這份錄製：它的感測器組合與錄製用的車相同（Robin-W 與 ZED X Mini），LiDAR 位置也相同，所以 NDT 看到的掃描和在車上時完全一樣。只有當你自己的實例裝的是同一組感測器時，才改用它：

```bash
just map replay sim data/indoor-course-run/map data/indoor-course-run/bag
```

它把初始位姿設在地圖原點（也就是一圈的起點），並在 bag 結束時寫出定位報告：

```
Localization: data/indoor-course-run/bag_replay_<stamp>
  duration_s         160.0
  localized_share    1.0
  nvtl_median        3.101
  nvtl_min           1.938
  nvtl_gate          2.0
  scan_to_map        {'scans': 289, 'median_m': 0.1759, 'p90_m': 0.3335, 'points_on_map': 1.0}
```

NDT 整圈都維持住位姿，掃描點與地圖表面的距離中位數在 0.18 m 以內。各數值的意義見
[定位診斷](../guides/localization-diagnostics.md)。

## 疑難排解

| 症狀 | 原因 |
|---|---|
| 車子從不為箱子停下 | 啟動模擬器時沒有加 `enable_object_recognition:=true` |
| 開啟避讓時，在停車線之後緊急停車 | `resample_interval_for_output` 仍是 4.0 |
| 車子切過迴轉圓弧 | `center_line_resolution` 仍是 5.0 |
| 修改沒有效果 | 參數檔在啟動時讀取：重新啟動 `just sim rc` |

## 相關

- [13. 路線規劃與自動駕駛](13-ndt-lap.md)與[14. 障礙物偵測與停車](14-stop-for-an-obstacle.md)：在真車上的流程
- [窄車道規劃秘訣](../guides/customizing/planning-recipes.md)：更深入的速度、迴轉、停車與避讓設定
- [資料集與 Rosbag](../running/datasets.md)：這份賽道錄製與其他錄製並列
