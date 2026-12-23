<!--
Translation Metadata:
- Source file: 13-ndt-lap.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 13. 路線規劃與自動駕駛

把車放在起始標記上，告訴 Autoware 它在哪裡，給它一個目標，然後按下 **Auto**：它會用 NDT 對照[第 11 章](11-build-the-map.md)的地圖定位、規劃繞行迴路，並自己開完一圈。

這就是在全尺寸車輛上操作 Autoware 的方式（同樣的啟動、同樣的 RViz 工具、同樣的面板），只是換成走廊裡的一台 1:10 小車。

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../../figures/labs/lab3/auto-lap-phone.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/labs/lab3/auto-lap-phone.webm" type="video/webm">
  </video>
  <figcaption>車子在走廊迴路上自動行駛一圈：沒有人在操控。</figcaption>
</figure>

| | |
|---|---|
| **你將會** | 在 RC 模擬器中預演這一圈、在你的地圖上啟動 Autoware、初始化定位、設定一個目標、行駛並錄製一圈，再回頭閱讀過程 |
| **你需要** | 第 11 章的地圖資料夾（檢查已通過）與第 12 章良好的定位報告；車子；**第二個人拿著遙控器**，隨時準備接手 |
| **時間** | 在車上一個時段；每圈兩分鐘 |
| **先備內容** | [在車上執行](../running/on-the-vehicle.md)、[NDT 調校](../guides/ndt-tuning.md)、[最小風險操作](../guides/mrm.md) |

!!! danger "由誰停車"
    每次自動行駛都要有人拿著遙控器，一有任何不對勁就立刻切換到手動。絕對不要伸手到迴路上去抓移動中的車。

## 模擬器預演

在實體車靠近迴路之前，先在 [RC 模擬器](../guides/rc-simulator.md)中行駛它：相同的規劃設定，以及車子自己的車輛介面，沒有感測器，也沒有定位會出錯。這就是下面那套流程的預演：

```bash
just sim rc map:=$HOME/maps/corridor
```

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../../figures/labs/lab3/psim-lap.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/labs/lab3/psim-lap.webm" type="video/webm">
  </video>
  <figcaption>在模擬中行駛範例迴路一圈（4 倍速）：初始姿態設在起點，一個目標設在其後方 1 m，按下 Auto。</figcaption>
</figure>

1. **初始姿態。** 模擬器會把車放在地圖原點，朝向 +x。如果你的迴路以另一個方向離開起始標記，請使用 **2D Pose Estimate**：在原點按下，並朝起始方向拖曳。AutowareStatePanel 會顯示 **Localization | Initialized**。
2. **2D Goal Pose**：在迴路上 **車子後方約 1.0 m** 處、起點之前的那個 lanelet 中按下，並朝行駛方向拖曳。路線會繞行整個迴路；面板顯示 **Routing | Set**。
3. **Auto**。車子會繞行迴路並停在目標處。如果它不動，請把目標再往後設約 0.3 m，然後再按一次 Auto。

=== "初始姿態"
    ![在起點使用 2D Pose Estimate](../figures/labs/lab3/psim_1_initial_pose.webp)
=== "目標"
    ![在起點後方 1 m 使用 2D Goal Pose：繞行迴路的路線](../figures/labs/lab3/psim_2_goal_pose.webp)
=== "Auto"
    ![Auto：車子繞行迴路](../figures/labs/lab3/psim_3_auto.webp)

!!! note "預演看不出來的事"
    模擬器沒有感知，所以對你的牆壁一無所知：畫得太靠近牆的車道，在這裡仍會行駛得很完美。它也沒有整體速限；車子會以你的 lanelet 的速限行駛。

## 在車上繞圈的流程

1. **檢查兩顆電池**，把車放在起始標記上並保持靜止。
2. **終端機 1：在你的地圖上啟動 Autoware。** 請保留引號：`just launch` 把所有啟動參數當作一個參數。

    ```bash
    just launch "vehicle_id:=car_b map_path:=$HOME/maps/corridor localization_preset:=indoor pose_source:=ndt use_ntrip:=false"
    ```

    終端機有顯示器時，RViz 會隨之開啟。

3. **終端機 2：開始錄製這一圈**，要在設定初始姿態之前。bag 會寫到 `rosbags/run_<date>_<time>`。

    ```bash
    just map record --vehicle-id car_b --kind run --map $HOME/maps/corridor
    ```

4. **2D Pose Estimate**：在起始標記上車子的位置按下，並朝起始方向拖曳，也就是迴路檢查的 hint 所指的軸。等到面板顯示 **Localization | Initialized**，且 LiDAR 掃描落在地圖的牆上。
5. **2D Goal Pose**：設在 **車子後方約 1.0 m**、起點之前的那個 lanelet 中，朝行駛方向拖曳。面板顯示 **Routing | Set**，路線繞行整個迴路。按下 **Auto**。車子會繞行迴路並停在目標處。

    如果按下 Auto 後車子不動，請把目標再往後設約 0.3 m，然後再按一次 Auto。如果 **Auto** 是灰色的，在另一個終端機執行 `just tool preflight`，它會逐步檢查執行中的堆疊，並指出是什麼擋住了它。

6. **先停止錄製。** 車子停下之後，在終端機 2 按 Ctrl-C，並等待錄製程式結束；之後才在終端機 1 按 Ctrl-C。如果先停止 Autoware，這一圈的主題會在 bag 關閉之前就結束，最後一段便會遺失。

![自動行駛一圈時的 RViz：繞行迴路的路線，以及落在牆上的 LiDAR 掃描](../figures/labs/lab3/rviz-corridor.webp)

!!! warning "只能有一個錄製程式"
    在 ROS 2 Humble 上，每個 `ros2 bag record` 都是節點 `/rosbag2_recorder`。如果啟動第二個（另一個 `just map record`、`just bag record`，或任何其他的），Autoware 的重複節點檢查就會回報 ERROR，讓 **Auto** 一直無法使用。

## 室內啟動設定

這就是 AutoSDV 平常的啟動，除了車輛之外多了四個參數：

| 參數 | 原因 |
|---|---|
| `map_path:=` | 使用你的地圖資料夾，而不是預設地圖 |
| `localization_preset:=indoor` | 適合小型室內場地的定位設定，見下方 |
| `pose_source:=ndt` | Autoware 內建的 NDT，也就是量測室內設定時所用的匹配器；預設是 CUDA 版本 |
| `use_ntrip:=false` | 室內沒有 GNSS 修正資料 |

之所以有 **室內預設組態**，是因為原廠設定在走廊中會失敗：

| 它改變的內容 | 所取代的原廠行為 |
|---|---|
| NDT 的 `required_distance`，由 10 m 改為 3 m | 最遠的點比這個距離還近的掃描會被略過。走廊在裁切之後最遠的點約為 5 m，所以 *每一次* 掃描都被略過 |
| NDT 的輸入：0.2 m 體素與 3000 個點 | 使用原廠的 0.5 m 體素時，在 2 m 寬的走廊中，120° 的 Robin-W 掃描只留給 NDT 約 180 個點 |
| 地圖濾波器會載入整張地圖 | 原廠的動態載入器是為城市地圖設計的，遇到小地圖會當掉，並連帶讓點雲容器停擺 |

這些檔案位於 `autosdv_launch` 的 `config/localization/indoor/`。

**規劃設定不需要任何參數。** 它們跟隨車輛型號：使用 `vehicle_model:=autosdv_vehicle` 時（每台 AutoSDV 車輛都使用它），啟動會從車輛套件載入小車用的檔案。若使用 Autoware 的原廠檔案，剛好位於起點後方的目標會在你按下 Auto 的瞬間就算作 *已抵達*。模擬器載入的是相同的檔案，預演因此才有意義。

!!! note "堆疊需要感知"
    行為規劃會等待佔據網格，緊急煞車則會等待障礙物點雲，所以 `launch_perception:=false` 哪裡也去不了。

## 速限

在每個 lanelet 上，車子以兩個限制中較低的那個行駛：lanelet 自己在 Vector Map Builder 中設定的 `speed_limit`，以及從 [`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml) 讀取的 **整體速限**：

```yaml
max_speed_kmh: 3.0
```

它一開始是 3 km/h。在車子能可靠地繞圈之前請維持這個值，之後再提高：編輯、存檔，堆疊就會 **在一秒內套用，不需重新啟動**。高於 10 km/h 或不是正數的值會被拒絕，並保留先前的速限；play_launch 網頁介面中 `autosdv_speed_limit` 節點的紀錄會說明是哪一種情況。

請逐步提高。NDT 的誤差會隨速度增加，而且先出現在轉角：每次掃描是車子轉彎時掃過 0.1 s 所得，卻以單一姿態放置。相對地，lanelet 的速限是在堆疊啟動時讀取的；重新匯出地圖或執行 `just map lanelet-speed` 之後，請重新啟動。

## 繞圈檢討

這份行駛 bag 含有定位輸出與地圖，所以[第 12 章](12-localize-on-the-map.md#步驟-4定位報告)的報告可以直接用在它上面：

```bash
ros2 run autosdv_map_tools localization_report rosbags/run_20261127_101500
```

至於駕駛本身，請在 PlotJuggler（`just tool plotjuggler`）中開啟 bag，並查看：

| 問題 | 主題 |
|---|---|
| 開多快，維持多久 | `/vehicle/status/velocity_status` |
| 車子是否維持在自動駕駛模式 | `/api/operation_mode/state` |
| 是否發生緊急停車 | `/api/fail_safe/mrm_state` |
| 規劃為何讓車子減速或停下 | `/api/planning/velocity_factors` |

有兩件事是 bag **看不出來** 的：碰撞，以及用遙控器接手；此時操作模式仍會是自動駕駛。拿著遙控器的人要把這些記下來。

請保留每一份 bag，練習的圈數也一樣：評斷調校成效的方法，就是比較以不同設定行駛的各圈。從起始標記開始的一圈，也能和建圖 bag 完全一樣地對照地圖重播：

```bash
just map replay car_b $HOME/maps/corridor rosbags/run_20261127_101500
```

## 行駛調校

Autoware 的規劃與控制參數是為道路車輛設定的；用在走廊中的 1:10 小車上會處處卡住。更動任何參數之前，請先檢查迴路的設計（[第 11 章](11-build-the-map.md#迴路設計)）與地圖：地圖中沒有的牆會被看成障礙物。然後：

| 車子的行為 | 該看哪裡 |
|---|---|
| 前方或緊鄰車道旁有牆或物體時，停下或不肯起步 | `obstacle_stop.param.yaml`：`stop_margin`（5.0 m）、`lateral_margin`（0.3 m） |
| 在牆邊減速 | `obstacle_slow_down.param.yaml`：`min_lat_margin`、`max_lat_margin` |
| 緊急停車；面板的 *MRM Behavior* 顯示 `emergency_stop` | `autonomous_emergency_braking.param.yaml`：`expand_width`、`longitudinal_offset_margin`、`collision_keeping_sec`；`control_validator.param.yaml`：`max_distance_deviation`（1.0 m） |
| 靠近邊界時被判定離開車道 | `lane_departure_checker.param.yaml`：`footprint_margin_scale`、`footprint_extra_margin`，但請先檢查 lanelet 的寬度 |
| 過彎極慢，起步猶豫 | `velocity_smoother.param.yaml`（小車用檔案）：`lateral_acceleration_limits`、`min_curve_velocity`、`engage_velocity` |
| 左右搖擺，或切過轉角內側 | `mpc.param.yaml`：`mpc_weight_lat_error`、`mpc_weight_heading_error`、`mpc_weight_steering_input` |
| 失去位置，或姿態落後於車子 | `config/localization/indoor/` 中的檔案：`resolution`、`max_iterations`、`required_distance`，以及 NDT 的輸入檔。參閱 [NDT 調校](../guides/ndt-tuning.md) |
| 每次停車後有一分鐘一頓一頓地前進 | 不是 Autoware：車子的速度控制器尚未調校，停留在 ESC 的維持 PWM 與啟動 PWM 之間。請調校它：[調校與測試](../guides/vehicle-control/tuning-and-testing.md) |

這些檔案位於兩個地方：

- **小車用檔案**，七個與 Autoware 不同的規劃檔案：[`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning)。它的 README 說明每一個為何變更。[`src/launcher/autosdv_launch/config/planning/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/planning) 中的同名檔案不會在車上被讀取；
- **其他所有檔案**：[`src/launcher/autosdv_launch/config/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config)，配置與 Autoware 自己的 `autoware_launch/config/` 完全相同。

一次只改一個值，並以錄製下來的一圈來評斷。參數檔在啟動時讀取，所以編輯之後請重新啟動堆疊。AutoSDV 的 [`docs/guides/planning-rc-tuning.md`]([[ autosdv_src ]]/docs/guides/planning-rc-tuning.md) 列出每一種停車背後的參數與其數值。

!!! warning "這不算調校"
    緊急檢查保護著車子與走廊。如果一個值實際上等於停用某項檢查，那就不是調校。

## 疑難排解

| 症狀 | 可能原因或處理方式 |
|---|---|
| **Auto** 一直無法使用 | 有第二個 bag 錄製程式在執行、車子尚未定位，或目標落在起點自己的 lanelet 中；`just tool preflight` 會指出原因 |
| 使用 2D Pose Estimate 時出現 *The vehicle is not stopped* | Autoware 需要輪速維持為零達 3 s；讓車子保持靜止並等待 |
| 按下 Auto 後車子不動 | 把目標再往後設約 0.3 m；檢查它是否位於起點 *之前* 的那個 lanelet |
| 掃描落在牆的旁邊；NVTL 偏低 | 初始姿態拖曳的方向錯誤（請檢查起始方向），或在 NDT 收到掃描之前就設定了姿態 |
| 車子在前方什麼都沒有時，提早數公尺停下 | 有牆或柱子落在規劃器的裕度之內：先把迴路重畫到中間，再看 `obstacle_stop` |
| 起步後不久就緊急停車 | 追蹤誤差超過 `max_distance_deviation`，或 AEB 看到了牆；見調校表 |
| bag 中缺少這一圈的結尾 | Autoware 在錄製程式之前就停止了 |
