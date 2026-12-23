<!--
Translation Metadata:
- Source file: planning-recipes.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 窄車道規劃秘訣

四種 Autoware 機制涵蓋了專案對小型車規劃器的大部分要求：改變速度、掉頭、在路邊停車，以及通過障礙物。每一種都說明機制與檔案、AutoSDV 隨附的數值在 1 m 車道中的表現、有效的修改，以及陷阱。

!!! note "在模擬中測試，未在車上測試"
    這裡的每個數值都是在模擬中測試的，使用 AutoSDV 的[RC 規劃檔](settings.md#rc-規劃檔)，速度 3-5 km/h。它們是你自己測試的起點，不是為某台車調校好的數值。

檔案位於兩個地方（原因見[設定的解析順序](settings.md#rc-規劃檔)）：

| 檔案 | 資料夾 |
|---|---|
| `velocity_smoother`、`trajectory_checker`、`goal_planner` 的 `.param.yaml` | [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning)，車輛自己的數值（一個子模組） |
| `obstacle_stop`、`static_obstacle_avoidance` 的 `.param.yaml` | [`src/launcher/autosdv_launch/config/planning/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning)，Autoware 的數值 |

節點在啟動時讀取參數：編輯後請重新啟動堆疊。不要依賴對執行中的節點使用 `ros2 param set`；它對某些參數有效、某些無效。

## 範例地圖

在室內走廊往返一趟：從起點標記沿北側走廊開到盡頭，掉頭，回到起點旁的目標。車道寬 1.0 m，單行。

<div class="grid" markdown>

![疊在點雲上的範例地圖](../../figures/guides/customizing/example-map.webp)

![RViz 中帶有路線的範例地圖](../../figures/guides/customizing/example-map-route.webp)

</div>

| lanelet | 內容 | 轉向 |
|---|---|---|
| 1041 | 去程：沿走廊北側往東，15 m | 直行 |
| 1044 | 盡頭的迴轉，半徑 0.9 m | 右 |
| 1047 | 回程：沿南側往西，朝向起點 | 直行 |

在 [Vector Map Builder](../../tutorial/vector-map-builder.md) 中於你自己的點雲上繪製，如[第 11 章](../../tutorial/11-build-the-map.md)所示。

## 速度層級

**機制。**要求的速度是三個限制中的最小值，再由速度平滑器轉換成符合加速度、急動度與曲率限制的速度曲線：

| 層級 | 在哪裡設定 | 何時生效 |
|---|---|---|
| 每個 lanelet 的 `speed_limit` | 地圖（`lanelet2_map.osm`） | 啟動時 |
| 整體限制 | [`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml) 的 `max_speed_kmh`（最多 10），發佈在 `/planning/scenario_planning/max_velocity_default` | 儲存後約一秒內 |
| 速度平滑器 | `velocity_smoother.param.yaml` | 啟動時 |

`autosdv.launch.yaml` 會啟動整體限制的節點（以 `use_speed_limit:=false` 關閉）；路徑規劃與 RC 模擬器不會，所以那裡只有 lanelet 的限制與 RViz 限制速度。從 RViz 設定的速限也會送到 `max_velocity_default`，並維持到 YAML 檔下一次改變，又以檔案為準。

![一次執行中的速度層級](../../figures/guides/customizing/speed-layers.webp)

*範例地圖上的一次執行，lanelet 1047 設為 4 km/h：命令速度跟隨最低的限制，而且每次改變都是斜坡。*

**陷阱。**

- 平滑器的彎道減速在這些速度下從不觸發（`min_curve_velocity` 2.0 m/s 高於你會設定的任何限制），所以車輛不會自行為迴轉減速；在 6 km/h 時，它是貼著車道外緣轉彎的。請為急彎設定較低的 lanelet 限制。
- 兩個人設定限制（RViz 與檔案）會造成混亂；請約定一個。

**延伸閱讀。**Autoware [velocity_smoother](https://autowarefoundation.github.io/autoware_core/main/planning/autoware_velocity_smoother/)，以及 lanelet 的 [`speed_limit` 標籤](https://github.com/autowarefoundation/autoware_lanelet2_extension/blob/main/autoware_lanelet2_extension/docs/lanelet2_format_extension.md)。

## 路線、迴轉與 AD API 腳本

**機制。**任務規劃器把目標（與可選的路徑點）轉換成下游一切所跟隨的 lanelet 序列。在 Autoware 1.5.0 上車輛只能前進，所以迴轉是 lanelet 的拓撲：去程、迴轉與回程 lanelet 在地圖中相連。最小迴轉半徑是運動學自行車模型的極限

$$
R = \frac{\text{wheel\_base}}{\tan(\text{max\_steer\_angle})} = \frac{0.319}{\tan 0.349} \approx 0.88\ \text{m}
$$

（`autosdv_vehicle_description/config/vehicle_info.param.yaml`）。**規劃中沒有任何東西會拒絕比這更急的迴轉 lanelet。**

**隨附數值的表現。**在範例地圖上，隨附的數值能開過 0.9 m 的迴轉，轉向處於飽和：0.9 m 的迴轉已在車輛能力的邊緣。

![迴轉弦線與過急的 lanelet](../../figures/guides/customizing/uturn-radius.webp)

*左：以 4 m 重新取樣時，速度平滑器把 0.9 m 的迴轉切成弦線。右：實際行駛 0.7 m 的 lanelet：車輛仍受限於約 0.9 m，並離開車道。*

**重新取樣的修改。**速度平滑器在前 2 s 之後，每隔 `sparse_min_interval_distance`（Autoware 為 4 m）重新取樣路徑。四公尺的弦線把 0.9 m 的半圓切成數段，航向跳動超過規劃驗證器 2.0 rad 的限制，車輛便在轉彎前停住不再走，診斷中出現 `planning_validator: trajectory_validation_relative_angle`。依全尺寸車輛設定的數值可能會讓小型車出錯，而且問題浮現的模組不是真正出錯的那一個。

| 檔案 | 參數 | Autoware | AutoSDV |
|---|---|---|---|
| `velocity_smoother.param.yaml` | `sparse_min_interval_distance` | 4.0 | 0.5（標有 `AutoSDV rc:`） |

關閉該項檢查（`trajectory_checker.relative_angle.enable: false`）也能讓車輛通過，但移除的是安全檢查而非原因。

**陷阱。**

- 車輛無法跟隨比 0.88 m 更急的迴轉：在 0.7 m 的 lanelet 上行駛時，車身一部分超出車道約 0.2 m，且沒有警告。繪製前請先在紙上檢查轉彎半徑。
- 目標必須位於路線上起點 lanelet *之前*的 lanelet 中（每圈一個目標）；在往返路線上，請把它放在回程的 lanelet。

**以腳本設定路線。**RViz 所做的一切都是 AD API 服務，所以一次執行可以精確重複：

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

把 `X`、`Y`、`QZ`、`QW` 換成數字；[階梯](debugging.md#無法進入自動駕駛的檢查階梯)中的狀態主題顯示每一步何時生效。若用 Python，[`scripts/testing/rc_sim/smoke.py`]([[ autosdv_src ]]/scripts/testing/rc_sim/smoke.py) 會進行設定路線與啟用自動駕駛的呼叫，並等待狀態主題。

**延伸閱讀。**Autoware [MPC 橫向控制器](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_mpc_lateral_controller/)。

## 路邊停車

**機制。**行為路徑規劃器的目標規劃模組（`goal_planner.param.yaml`）在要求的目標附近搜尋靠邊停車的目標並規劃移過去的路徑，**只在路線請求允許修改目標時**才搜尋：

| 你如何設定目標 | `allow_goal_modification` | 結果 |
|---|---|---|
| RViz 的「2D Goal Pose」 | false | 固定的目標：路徑正好結束在你給的姿態 |
| RViz 的路線工具（`/rviz/routing/rough_goal`，在 AutoSDV 的 RViz 版面中） | true | 目標規劃器會搜尋靠邊停車的目標 |
| `/api/routing/set_route_points` | 依你在 `option` 中的設定 | 兩者皆可 |

不需要 `road_shoulder` lanelet；靠邊的一側是 `parking_policy: "left_side"`。

**隨附數值在 1 m 車道中的表現。**允許修改目標時，隨附的數值**找不到任何候選目標，車輛從不離開起點**（`/planning/planning_factors/goal_planner` 回報 `no goal candidate`）：距左邊界 0.75 m 的 `margin_from_boundary` 加上車輛 0.333 m 的寬度，會落在 1.0 m 車道之外。

**有效的修改。**

| `goal_planner.param.yaml` | 隨附 | 測試 |
|---|---|---|
| `goal_planner.goal_search.margin_from_boundary` | 0.75 | 0.05 |
| `goal_planner.pull_over.lane_departure_check_expansion_margin` | 0.2 | 0.0 |
| `goal_planner.goal_search.max_lateral_offset` | 1.0 | 0.3 |
| `goal_planner.goal_search.lateral_offset_interval` | 0.5 | 0.1 |
| `goal_planner.goal_search.goal_search_interval` | 2.0 | 0.5 |

使用這些數值時，車輛在要求的目標旁停下，往牆偏 0.28 m。這個餘裕必須至少等於 `lane_departure_check_expansion_margin`，否則找不到路徑。使用隨附的橫向偏移與間隔時，規劃器可能選中中心線右側的候選，停在錯誤的一側。

**最省事的替代方案。**只要停在牆邊時，給一個從中心線往牆偏約 0.28 m 的固定目標：路徑在那裡結束，不需要調校目標規劃器。

**陷阱。**

- 設定路線後約 3 s 內，該模組會先回報 `no path candidate` 或 `dynamic object risk` 才做出決定；車輛有時在啟用後等了約 10 s 才移動。
- RC 規劃檔中關閉了倒車與自由空間停車：車輛在 Autoware 1.5.0 上無法倒車，而平行停進狹窄的車位需要倒車。

**延伸閱讀。**Autoware [goal_planner](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_goal_planner_module/)。

## 避障

**機制。**有兩個模組會爭相處理車道中靜止的物件：

- **靜態避障**（行為路徑規劃器）把路徑移開繞過它：`static_obstacle_avoidance.param.yaml`；
- **障礙物停車**（動作速度規劃器）在路徑上任何東西之前停車：`obstacle_stop.param.yaml`。

使用 `perception_preset:=lidar_only` 時，地板上的箱子是分類為 `UNKNOWN` 的 LiDAR 分群，所以適用避障模組的 `unknown` 設定。在 RC 模擬器中請以 `enable_object_recognition:=true` 啟動；[教學 15](../../tutorial/15-integration-test.md) 從命令列放置下方所用的箱子。

**隨附數值在 1 m 車道中的表現。**不會偏移：**障礙物停車先把車停下**，約在箱子前 `stop_margin`（5 m）處。避障模組的餘裕在 1 m 車道中沒有偏移的空間。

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
| 同上 | `avoidance.resample_interval_for_output` | 4.0 | 0.5 |
| `obstacle_stop.param.yaml` | `obstacle_stop.stop_planning.stop_margin` | 5.0 | 1.0 |
| 同上 | `obstacle_stop.stop_planning.terminal_stop_margin`、`min_behavior_stop_margin` | 3.0 | 0.5 |
| 同上 | `obstacle_stop.obstacle_filtering.lateral_margin.nominal.unknown` | 0.3 | 0.02 |

使用這些數值時，車輛往右偏移，以約 0.09 m 間隙通過，回到中央並抵達。每一項修改都有作用：沒有 `nominal_avoidance_speed` 1.0 時，返回的偏移約長 25 m；沒有障礙物停車的橫向餘裕時，它仍會擋住偏移後的路徑；沒有 `resample_interval_for_output` 0.5 時，規劃驗證器會拒絕路徑（「yaw angle varies too fast」），車輛在到達箱子之前就以 MRM 收場。AutoSDV 的 `develop` 自 0.2.0 版之後已改為 0.5。

**陷阱。**

- **距離目標 20 m 以內不會避障**（`avoidance.target_filtering.object_check_goal_distance`）；這樣的物件由障礙物停車處理。在每圈一個目標的路線上，目標就在起點後方，所以最後 20 m 不會避開任何東西。請把障礙物放在路線的前段，或把一圈拆成兩條路線。
- **相鄰車道會改變一切。**左側有一條共用邊界的同向車道時，*隨附*的餘裕會讓車輛偏移進入那條車道。
- 模擬中 0.09 m 的間隙，對姿態誤差有幾公分的實車來說非常小；信任它之前請先量測你的定位誤差。

**延伸閱讀。**Autoware [static_obstacle_avoidance](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/)、[路徑偏移器的設計](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/docs/behavior_path_planner_path_generation_design/)、[obstacle_stop](https://autowarefoundation.github.io/autoware_core/main/planning/motion_velocity_planner/autoware_motion_velocity_obstacle_stop_module/)。

公開的 Autoware 文件跟隨 Autoware 的 `main` 分支，而不是 1.5.0：請用它了解概念，並以 1.5.0 的檔案為準取得參數名稱與預設值。
