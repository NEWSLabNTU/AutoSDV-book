<!--
Translation Metadata:
- Source file: planning-recipes.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 窄車道規劃秘訣

四種 Autoware 機制涵蓋了專案對小型車規劃器的大部分要求：改變速度、掉頭、在路邊停車，以及通過障礙物。對每一種，本頁說明它的機制與檔案、AutoSDV 隨附的數值在 1 m 車道中的表現、有效的參數修改，以及陷阱。

!!! note "在模擬中測試，未在車上測試"
    這裡的每個數值都是在模擬中測試的，使用 AutoSDV 的[RC 規劃檔](settings.md#rc-規劃檔)，速度 3-5 km/h，在下方的範例地圖與一條筆直的測試車道上。它們是你自己測試的起點，不是為某台車調校好的數值。

每個秘訣都指名要編輯的檔案。它們位於兩個地方，原因見[設定的解析順序](settings.md#rc-規劃檔)：

| 檔案 | 資料夾 |
|---|---|
| `velocity_smoother`、`trajectory_checker`、`goal_planner` 的 `.param.yaml` | [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning)，車輛自己的數值（一個子模組） |
| `obstacle_stop`、`static_obstacle_avoidance` 的 `.param.yaml` | [`src/launcher/autosdv_launch/config/planning/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning)，Autoware 的數值 |

參數在節點啟動時讀取：編輯之後，請重新啟動堆疊。對執行中的節點使用 `ros2 param set`，對某些參數會改變結果，對其他的則不會；不要依賴它。

## 範例地圖

在室內走廊往返一趟：離開起點標記，沿北側走廊開到盡頭，掉頭，再回到起點旁的目標。車道寬 1.0 m，單行。

<div class="grid" markdown>

![疊在點雲上的範例地圖](../../figures/guides/customizing/example-map.webp)

![RViz 中帶有路線的範例地圖](../../figures/guides/customizing/example-map-route.webp)

</div>

| lanelet | 內容 | 轉向 |
|---|---|---|
| 1041 | 去程：沿走廊北側往東，15 m | 直行 |
| 1044 | 盡頭的迴轉，半徑 0.9 m | 右 |
| 1047 | 回程：沿南側往西，朝向起點 | 直行 |

你可以用同樣的方式，在 [Vector Map Builder](../../tutorial/vector-map-builder.md) 中於你自己的點雲上繪製，如[第 11 章](../../tutorial/11-build-the-map.md)所示。

## 速度層級

**機制。**要求車輛行駛的速度是三個限制中的最小值，再由速度平滑器轉換成符合加速度、急動度與曲率限制的速度曲線：

| 層級 | 在哪裡設定 | 何時生效 |
|---|---|---|
| 每個 lanelet 的 `speed_limit` | 地圖（`lanelet2_map.osm`） | 啟動時 |
| 整體限制 | [`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml) 的 `max_speed_kmh`（最多 10），發佈在 `/planning/scenario_planning/max_velocity_default` | 儲存後約一秒內 |
| 速度平滑器 | `velocity_smoother.param.yaml` | 啟動時 |

`autosdv.launch.yaml` 會啟動整體限制的節點（以 `use_speed_limit:=false` 關閉）。路徑規劃模擬器與 RC 模擬器不會，所以在那裡只有 lanelet 的限制與 RViz 會限制速度。

從 RViz 設定的速限也會送到 `max_velocity_default`；速限節點會採用它並持續發佈，直到 YAML 檔下一次改變，這時又以檔案為準。

![一次執行中的速度層級](../../figures/guides/customizing/speed-layers.webp)

*範例地圖上的一次執行，lanelet 1047 設為 4 km/h：命令速度跟隨最低的限制，而且每次改變都是斜坡。*

| 路段 | 檔案 | RViz | lanelet | 命令值 |
|---|---|---|---|---|
| 去程 | 3 km/h | - | 10 km/h | 0.83 m/s（3 km/h） |
| 去程 | 檔案改為 1.5 | - | 10 | 0.42 m/s，約 2 s 後穩定 |
| 去程 | 1.5 | 6 km/h | 10 | 1.67 m/s（6 km/h）：RViz 覆寫 |
| 回程 | 1.5 | 6 | 4 | 1.11 m/s（4 km/h）：lanelet 較低 |
| 回程 | 檔案改為 2 | （被覆寫） | 4 | 0.56 m/s（2 km/h）：以檔案的改變為準 |

**陷阱。**

- 速度的改變是斜坡，不是階梯：平滑器會限制加速度與急動度。
- 平滑器的彎道減速在這些速度下從不觸發（`min_curve_velocity` 2.0 m/s 高於你會設定的任何限制），所以車輛不會自行為迴轉減速；在 6 km/h 時，它是貼著車道外緣轉彎的。請為急彎設定較低的 lanelet 限制。
- 兩個人同時設定限制（RViz 與檔案）會造成混亂；請約定只用其中一個。

**延伸閱讀。**Autoware [velocity_smoother](https://autowarefoundation.github.io/autoware_core/main/planning/autoware_velocity_smoother/)；Y. Shimizu et al., "Jerk Constrained Velocity Planning for an Autonomous Vehicle: Linear Programming Approach", ICRA 2022；lanelet 的 [`speed_limit` 標籤](https://github.com/autowarefoundation/autoware_lanelet2_extension/blob/main/autoware_lanelet2_extension/docs/lanelet2_format_extension.md)。

## 路線、迴轉與 AD API 腳本

**機制。**任務規劃器把目標（與可選的路徑點）轉換成一串 lanelet；下游的一切都跟隨它。在 Autoware 1.5.0 上，車輛只能前進，所以迴轉是 lanelet 的拓撲：一個去程 lanelet、一個迴轉 lanelet 與一個回程 lanelet，在地圖中相連。車輛的最小迴轉半徑是運動學自行車模型的極限

$$
R = \frac{\text{wheel\_base}}{\tan(\text{max\_steer\_angle})} = \frac{0.319}{\tan 0.349} \approx 0.88\ \text{m}
$$

（`autosdv_vehicle_description/config/vehicle_info.param.yaml`）。**規劃中沒有任何東西會拒絕比這更急的迴轉 lanelet。**

**隨附數值的表現。**在範例地圖上（迴轉半徑 0.9 m），隨附的數值能開過迴轉：單一目標的路線，以及在回程上有一個路徑點的路線都抵達了，沒有驗證器或控制警告。整個轉彎期間，轉向命令飽和在車輛的極限，而實際行駛的半徑是 0.90 m：0.9 m 的迴轉已在車輛能力的邊緣。

![迴轉弦線與過急的 lanelet](../../figures/guides/customizing/uturn-radius.webp)

*左：以 4 m 重新取樣時，速度平滑器把 0.9 m 的迴轉切成弦線。右：實際行駛 0.7 m 的 lanelet：車輛仍受限於約 0.9 m，並離開車道。*

**為什麼更改重新取樣的間隔，以及它帶來的教訓。**使用 Autoware 上游的數值時，同一條路線會失敗：車輛行駛約 2 m 後就停住不再走，診斷回報 `planning_validator: trajectory_validation_relative_angle`，而日誌寫著 `planning trajectory yaw angle varies too fast`。速度平滑器對軌跡的前 2 s 密集地重新取樣，之後則稀疏地取樣，每隔 `sparse_min_interval_distance` 一個點，在上游是 4 m。四公尺的弦線會把 0.9 m 的半圓變成少數幾段，航向的跳動超過驗證器 2.0 rad 的限制，於是緊急停車在轉彎之前就把車停住。走廊迴圈的 90° 轉角承受得住 4 m 的弦線；180° 的轉彎則不行。

這個教訓可以推而廣之：**依全尺寸車輛設定的數值可能會讓小型車出錯，而且問題浮現的模組不是真正出錯的那一個。**

| 檔案 | 參數 | Autoware | AutoSDV |
|---|---|---|---|
| `velocity_smoother.param.yaml` | `sparse_min_interval_distance` | 4.0 | 0.5（標有 `AutoSDV rc:`） |

改為關閉該項檢查（`trajectory_checker.param.yaml` 的 `trajectory_checker.relative_angle.enable: false`）也能讓車輛通過，但那是移除安全檢查，而不是移除原因。

**陷阱。**

- 在一份迴轉半徑為 0.7 m 的地圖複本上，車輛一直不動，直到 `post_sparse_min_interval_distance` 也調低（1.0 改為 0.2）；之後它抵達了，但仍受限於約 0.9 m，所以轉得太寬，車身有一部分超出車道約 0.2 m，而且沒有任何警告。繪製之前，請先在紙上檢查轉彎半徑。
- 目標必須位於路線上起點 lanelet *之前*的 lanelet 中（每圈一個目標）；在往返路線上，請把它放在回程的 lanelet。
- 軌跡檢查器的曲率限制（1.2）在這些測試中從未觸發；擋下過急轉彎的不是它。

**以腳本設定路線。**RViz 所做的一切都是 AD API 服務，所以一次執行可以精確地重複：

```bash
# 1. 初始姿態（空的請求：由姿態初始化器估計；也可以傳入姿態）
ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization "{}"
# 2. 路線：map 座標系中的目標（與路徑點）；偏航角以四元數表示，z = sin(yaw/2)、w = cos(yaw/2)
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute "{}"
ros2 service call /api/routing/set_route_points autoware_adapi_v1_msgs/srv/SetRoutePoints \
  "{header: {frame_id: map}, option: {allow_goal_modification: false},
    goal: {position: {x: X, y: Y, z: 0.0}, orientation: {z: QZ, w: QW}}, waypoints: []}"
# 3. 啟用自動駕駛
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"
```

把 `X`、`Y`、`QZ`、`QW` 換成數字；[階梯](debugging.md#無法進入自動駕駛的檢查階梯)中的狀態主題會告訴你每一步何時生效。若要使用 Python，[`scripts/testing/rc_sim/smoke.py`]([[ autosdv_src ]]/scripts/testing/rc_sim/smoke.py) 會進行設定路線與啟用自動駕駛的呼叫，並等待狀態主題。

**延伸閱讀。**F. Poggenhans et al., "Lanelet2: A high-definition map framework for the future of automated driving", ITSC 2018；J. Kong et al., "Kinematic and dynamic vehicle models for autonomous driving control design", IV 2015；Autoware [MPC 橫向控制器](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_mpc_lateral_controller/)。

## 路邊停車

**機制。**行為路徑規劃器的目標規劃模組（`goal_planner.param.yaml`）會在所要求的目標附近搜尋靠邊停車的目標，並規劃一段移過去的路徑。它**只在路線請求允許修改目標時**才會搜尋：

| 你如何設定目標 | `allow_goal_modification` | 結果 |
|---|---|---|
| RViz 的「2D Goal Pose」 | false | 固定的目標：路徑正好結束在你給的姿態 |
| RViz 的路線工具（`/rviz/routing/rough_goal`，在 AutoSDV 的 RViz 版面中） | true | 目標規劃器會搜尋靠邊停車的目標 |
| `/api/routing/set_route_points` | 依你在 `option` 中的設定 | 兩者皆可 |

不需要 `road_shoulder` lanelet。靠邊停車的那一側由 `parking_policy: "left_side"` 決定。

**隨附數值在 1 m 車道中的表現。**允許修改目標時，隨附的數值**找不到任何候選目標，車輛從不離開起點**（`/planning/planning_factors/goal_planner` 回報 `no goal candidate`）：距左邊界 0.75 m 的 `margin_from_boundary` 加上車輛 0.333 m 的寬度，會落在 1.0 m 車道之外。

**有效的修改。**

| `goal_planner.param.yaml` | 隨附 | 測試 |
|---|---|---|
| `goal_planner.goal_search.margin_from_boundary` | 0.75 | 0.05 |
| `goal_planner.pull_over.lane_departure_check_expansion_margin` | 0.2 | 0.0 |
| `goal_planner.goal_search.max_lateral_offset` | 1.0 | 0.3 |
| `goal_planner.goal_search.lateral_offset_interval` | 0.5 | 0.1 |
| `goal_planner.goal_search.goal_search_interval` | 2.0 | 0.5 |

使用這些數值時，一趟目標在起點旁的往返，停在往牆偏 0.28 m、比要求的目標早 0.17 m 的地方，並判定抵達。這個餘裕必須至少等於 `lane_departure_check_expansion_margin`，否則找不到路徑。使用隨附的 `max_lateral_offset` 1.0 與間隔 0.5 時，第二排候選位於中心線右側，而規劃器選了其中一個，提早 4.2 m，在錯誤的一側而且沒到目標。每次執行中，車輛都停在路徑終點前 0.30-0.33 m（縱向控制器的平滑停車），橫向誤差最多 0.02 m。

**最省事的替代方案。**如果你只需要停在牆邊，請給一個固定的目標，從中心線往牆偏約 0.28 m：路徑會在那裡結束，不需要調校目標規劃器。

**陷阱。**

- 設定路線後約 3 s 內，該模組會先回報 `no path candidate` 或 `dynamic object risk`，之後才做出決定；車輛有時在啟用自動駕駛後等了約 10 s 才移動。
- RC 規劃檔中關閉了倒車與自由空間停車：車輛在 Autoware 1.5.0 上無法倒車，而平行停進狹窄的車位需要倒車。

**延伸閱讀。**Autoware [goal_planner](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_goal_planner_module/)；J. A. Reeds, L. A. Shepp, "Optimal paths for a car that goes both forwards and backwards", Pacific J. Math., 1990；D. Dolgov et al., "Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments", IJRR, 2010。

## 避障

**機制。**有兩個模組會爭相處理車道中靜止的物件：

- **靜態避障**（行為路徑規劃器）把路徑往側邊移，繞過它：`static_obstacle_avoidance.param.yaml`；
- **障礙物停車**（動作速度規劃器）在路徑上的任何東西前方停車：`obstacle_stop.param.yaml`。

使用 `perception_preset:=lidar_only` 時，地板上的箱子是分類為 `UNKNOWN` 的 LiDAR 分群，所以適用避障模組的 `unknown` 設定。

!!! note "箱子如何模擬沒有留下記錄"
    這些測試中的箱子是如何到達規劃的，並沒有記錄下來，所以在你依賴它的數字之前，請先重做測試。除非另外指定，RC 模擬器發佈的是空的物件清單：

    ```bash
    just sim rc map:=MAP_DIR enable_object_recognition:=true
    ```

    然後在 RViz 中放置虛擬物件。虛擬的車或行人是依它自己類別的餘裕判斷，而不是依下方 `unknown` 的那些。

**隨附數值在 1 m 車道中的表現。**不會偏移：**障礙物停車先把車停下**，約在箱子前 `stop_margin`（5 m）處。避障模組對未知物件的餘裕，加上它對可行駛區域的餘裕，在 1 m 車道中沒有留下偏移的空間。

![原始的停車與調校後的偏移](../../figures/guides/customizing/avoid-shift.webp)

*一個 0.3 m 的箱子，位於中心線左側 0.2 m：使用隨附的數值，車輛在它前方 5 m 停下（紅色）；使用下方的數值，它往右偏移並通過（綠色）。*

**有效的修改**（0.3 m 的箱子，中心在中心線左側 0.2 m，1.0 m 車道）：

| 檔案 | 參數 | 隨附 | 測試 |
|---|---|---|---|
| `static_obstacle_avoidance.param.yaml` | `avoidance.target_object.unknown.lateral_margin.soft_margin` | 0.5 | 0.1 |
| 同上 | `avoidance.target_object.unknown.lateral_margin.hard_margin` | -0.2 | 0.05 |
| 同上 | `avoidance.target_object.unknown.lateral_margin.hard_margin_for_parked_vehicle` | -0.2 | 0.05 |
| 同上 | `avoidance.avoidance.lateral.soft_drivable_bound_margin` | 0.3 | 0.05 |
| 同上 | `avoidance.avoidance.lateral.hard_drivable_bound_margin` | 0.3 | 0.05 |
| 同上 | `avoidance.avoidance.longitudinal.nominal_avoidance_speed` | 8.33 | 1.0 |
| `obstacle_stop.param.yaml` | `obstacle_stop.stop_planning.stop_margin` | 5.0 | 1.0 |
| 同上 | `obstacle_stop.stop_planning.terminal_stop_margin`、`min_behavior_stop_margin` | 3.0 | 0.5 |
| 同上 | `obstacle_stop.obstacle_filtering.lateral_margin.nominal.unknown` | 0.3 | 0.02 |

使用這些數值時，車輛在箱子前 7.5 m 往右偏移，以約 0.09 m 的間隙通過，回到中央並抵達。若沒有把 `nominal_avoidance_speed` 設為 1.0，返回的偏移約長 25 m，那是依 30 km/h 的車設定的。若沒有修改障礙物停車的橫向餘裕，它仍會擋住偏移後的路徑。

**陷阱。**

- **距離目標 20 m 以內不會避障。**物件若距路線目標不到 `avoidance.target_filtering.object_check_goal_distance`（20 m），就永遠不會成為避障對象；由障礙物停車處理它。在每圈一個目標的路線上，目標就在起點後方，所以最後 20 m 不會避開任何東西。把它降到 2 m 並不夠：返回的偏移還必須在目標前 `avoidance.avoidance.return_dead_line.goal.buffer`（3 m）處結束。請把障礙物放在路線的前段，或把一圈拆成兩條路線。
- **相鄰車道會改變一切。**左側有一條共用邊界的同向車道時，*隨附*的餘裕就可行，車輛往相鄰車道移動了 0.44 m；沒有相鄰車道時則停車。
- 在模擬中 0.09 m 的間隙，對姿態誤差有好幾公分的實車來說非常小；信任它之前，請先量測你的定位誤差。
- `ros2 param set` 能即時改變避障的餘裕；對障礙物停車的參數做同樣的事，則沒有移動停車點。請重新啟動以確保生效。

**延伸閱讀。**Autoware [static_obstacle_avoidance](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/)、[路徑偏移器的設計](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/docs/behavior_path_planner_path_generation_design/)、[obstacle_stop](https://autowarefoundation.github.io/autoware_core/main/planning/motion_velocity_planner/autoware_motion_velocity_obstacle_stop_module/)；M. Werling et al., "Optimal trajectory generation for dynamic street scenarios in a Frenét Frame", ICRA 2010。

公開的 Autoware 文件跟隨 Autoware 的 `main` 分支，而不是 1.5.0：請用它了解概念，並以 1.5.0 的檔案為準取得參數名稱與預設值。
