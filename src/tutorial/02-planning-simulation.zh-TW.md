<!--
Translation Metadata:
- Source file: 02-planning-simulation.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 2. 路徑規劃模擬

單獨看規劃組件。這裡沒有感測器、沒有定位、也沒有感知：你告訴車輛它在哪、要去哪，它就規劃一條路線、把它變成軌跡，然後跟著走。因為姿態是*給定*的，任何出錯的東西都是規劃決策。它不需要 GPU、rosbag 或感測器。

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/planning_sim_video/planning-sim.webm" type="video/webm">
  </video>
  <figcaption>整頁的流程：從儲存庫根目錄啟動、放置車輛、給它一個目標、切到自動駕駛，然後看它開到目的地。</figcaption>
</figure>

## 啟動

```bash
source /opt/autoware/1.5.0/setup.bash
source install/setup.bash

play_launch launch autosdv_launch planning_simulator.launch.xml \
  map_path:=$PWD/data/COSS-map-planning \
  vehicle_model:=autosdv_vehicle \
  sensor_model:=autosdv_sensor_kit
```

本書每一道啟動指令都是這個形狀：`play_launch launch`、一個 ROS 2 套件、該套件裡的啟動檔，再接 `name:=value` 參數。文法和 `ros2 launch` 相同，你也可以換成它（[為什麼本書用 `play_launch`](./06-play-launch.md)）。

那三個參數就是全部的設定：地圖、車輛描述與感測器套件描述。套件 `autosdv_launch` 是 AutoSDV 自己的一份 Autoware `autoware_launch`。`vehicle_model:=autosdv_vehicle` 提供真車的尺寸、轉向極限與規劃設定，所以軌跡是這台車能跟隨的。

??? note "`just` 捷徑"

    ```bash
    just coss planning-sim
    ```

    同樣的指令，另外加上 `--web-addr 0.0.0.0:8081`。等你走完這份教學，就用它。

在一台桌機上，啟動器會在一兩秒內回報所有節點就緒，而 RViz 大約一分鐘內可用。

## RViz 版面

![RViz 啟動時，載入了 COSS Park 地圖，尚未放置車輛](../figures/simulation/planning-01-startup.png)

- **工具列**，在最上方。你會用到 **`2D Pose Estimate`**、**`2D Goal Pose`** 與 **`2D Dummy Car`**。
- **AutowareStatePanel**，在左側：要盯著看的東西。啟動時它顯示：

    | 欄位 | 啟動時 |
    |---|---|
    | Autoware Control | 開 |
    | *（模式按鈕）* | `Auto` `Local` `Remote` `Stop`，選中 `Stop` |
    | Routing | **Unknown** |
    | Localization | **Uninitialized** |
    | Motion | Moving |
    | MRM State / Behavior | Inactive |

- **3D 檢視**，在中間：COSS Park 的 lanelet 地圖，白線是車道邊界。定位初始化之前沒有車輛。
- **Displays 面板**，在右側：每個管線組件一個群組，命名方式與[主題](../concepts/autoware-conventions.md)相同。

## 步驟 1：初始姿態

點選 **`2D Pose Estimate`**，然後在地圖上**按住並拖曳**：按下的位置決定位置，拖曳方向決定朝向。放開。

![設定初始姿態後：Localization Initialized，檔位 D](../figures/simulation/planning-02-pose-set.png)

| 欄位 | 之前 | 之後 |
|---|---|---|
| Localization | Uninitialized | **Initialized** ✓ |
| Routing | Unknown | **Unset** |
| Motion | Moving | **Stopped** |
| 檔位 | `P` | **`D`** |

盯著面板，而不是地圖：每個步驟都會先在那裡顯示，而失敗時幾乎都是某個欄位沒有改變。

!!! note "還有一個 `Initialize with GNSS` 按鈕"

    它是給戶外、有定位訊號的真實車輛用的。模擬中沒有 GNSS，所以請手動放置姿態。

## 步驟 2：目標姿態

點選 **`2D Goal Pose`**，然後在道路上別處按住並拖曳；拖曳決定抵達時的朝向。會出現兩樣東西：

- **路線（route）**：到目標的車道序列，依 lanelet 地圖計算一次。
- **軌跡（trajectory）**：帶有沿途速度的路徑，持續重新計算。控制器跟隨的是它。

`Routing` 會變成 **Set**。

![已設定目標：路線沿車道畫出，Routing 為 Set](../figures/simulation/planning-03-goal-set.webp)

### 路線未出現

被拒絕的目標什麼都不會說：`Routing` 就只是停在 `Unset`。兩個原因：

- **目標不在 lanelet 裡面。** 它必須落在地圖定義的車道內，這個範圍比看起來窄。朝向反而寬鬆（約 ±45°），所以請點在車道中間，而不是界線上。
- **堆疊還沒準備好。** mission planner 在啟動後約一分鐘內會拒絕目標。等一下再點一次。

!!! tip "一組已知可行的目標"

    這一組會行駛 28.4 公尺、最高 3.12 m/s，抵達誤差 0.1 公尺以內。

    | | x | y | 朝向 |
    |---|---|---|---|
    | 初始姿態 | −1.84 | −8.28 | 約 175° |
    | 目標 | −27.9 | −4.4 | 約 135° |

    座標是 `map` 座標系中的公尺（見[地圖與 Rosbag 資料](./05-map-and-rosbag.md)）。用眼睛放到一公尺以內就夠了。

## 步驟 3：自動駕駛

點選 AutowareStatePanel 中的 **`Auto`**。車輛跟隨軌跡，速度表上升，`Motion` 變成 `Moving`。

![Auto 行駛中：Motion 為 Moving，速度表顯示 13 km/h](../figures/simulation/planning-04-driving.webp)

**如果第一次點下去沒反應，就再點一次。** 路線設定完後的一兩秒內，操作模式還在切換，engage 會被無聲地拒絕。如果還是不動，就讀面板：`Routing | Unset` 表示沒有目標生效，`Localization | Uninitialized` 表示步驟 1 沒有生效。

## 實驗

### 虛擬障礙物

選擇 **`2D Dummy Car`** 並點在車輛前方的道路上。**路線不會變**，但**軌跡**會變：車輛會減速、停下或繞過去。`2D Dummy Pedestrian` 與 `2D Dummy Bus` 的用法相同，只是佔用面積與規則不同。

### 行駛中變更目標

在車輛移動時設定一個新的 `2D Goal Pose`。路線會從目前位置重新規劃。

### 管線主題

```bash
source /opt/autoware/1.5.0/setup.bash && source install/setup.bash

ros2 topic echo /planning/scenario_planning/trajectory --once
ros2 topic echo /control/command/control_cmd --once
ros2 topic hz /control/command/control_cmd
```

軌跡是規劃器的輸出；控制命令是控制器由它推導出的，在真車上會送到致動器。主題前綴說明了是哪個組件產出的；參閱 [Autoware 管線與主題名稱](../concepts/autoware-conventions.md)。

## 停止

在 `play_launch` 的終端機按 `Ctrl-C`，然後確認沒有殘留：

```bash
ros2 node list    # 應為空
```

## 路徑規劃模擬的限制

- **定位**：姿態是你斷言的；沒有任何感測器需要找出它
- **感知**：障礙物是因為你點了才出現，完全已知
- **感測**：沒有驅動程式執行，沒有點雲存在

下一頁會把這三者放回去，並以一段真實行駛的錄製來餵它們。

**接下來：** [3. 記錄重播模擬](./03-logging-simulation.md)
