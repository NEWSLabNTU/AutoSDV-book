<!--
Translation Metadata:
- Source file: 14-stop-for-an-obstacle.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 14. 障礙物偵測與停車

在你的迴圈車道上放一個紙箱，讓車子自己找到它：LiDAR 看見它，Autoware 的感知把點雲變成一個物件，規劃器則讓車子在它前方停下。本章沒有任何東西是為 AutoSDV 特別撰寫的；這就是 Autoware 自己的障礙物管線，和全尺寸車輛執行的是同一套，使用它隨附的裕度，並說明在 1:10 的車上為什麼要改動它們。

| | |
|---|---|
| **你將會** | 追蹤一個物件從點雲到停車的過程、在 RC 模擬器中用你自己的地圖預演停車、檢查箱子有沒有被偵測到、讓車子在它前方停下、量測停車距離、調校裕度 |
| **你需要** | 在[第 13 章](13-ndt-lap.md)跑完一圈的地圖資料夾與迴圈；車輛；一個紙箱；捲尺；**拿著遙控器的第二個人** |
| **時間** | 在桌前一小時，再加上車上的一個時段 |
| **先備內容** | [第 2 章](02-planning-simulation.md)（虛擬物件）、[第 11 章](11-build-the-map.md)、[第 13 章](13-ndt-lap.md)、[預設組態](../guides/presets.md)、[啟動與行駛除錯](../guides/customizing/debugging.md) |

!!! danger "障礙物絕不可以是人"
    請使用柔軟、輕的物體：一個空紙箱。絕不可以是人、手或腳，也不要用任何你捨不得讓車子撞上的東西，因為最初幾次執行正是偵測最可能失敗的時候。整體速限請保持在隨附的 3 km/h，而且每次自動駕駛都要有人拿著遙控器，隨時準備切換為手動。

!!! note "已測試的範圍"
    從 LiDAR 點到停車的整條鏈路，目前只在 car A 的模擬數位分身上看過它運作。還沒有人在真實車輛上錄下過程，所以請把本章的每個距離都當成要量測的對象，而不是保證。

## 步驟 1：從物件到停車的管線

車子會為箱子停下，是因為五個階段都認定它在那裡，而且擋住了路：

![從 LiDAR 點經過障礙物分割、分群、追蹤與預測，到達運動速度規劃器中的 obstacle_stop，由它輸出在箱子前方速度為 0 的軌跡；控制中的 AEB 直接讀取障礙物分割點雲](../figures/diagrams/obstacle-stop.webp)

**障礙物分割** 保留既不是地面、也不屬於地圖的點。三項設定決定什麼會留下來：

| 設定 | 值 | 檔案 | 作用 |
|---|---|---|---|
| `non_ground_height_threshold` | 0.10 m | `config/perception/obstacle_segmentation/ground_segmentation/ground_segmentation.param.yaml` | 離地高度低於此值的點視為地面 |
| `margin_max_z` | 1.0 m | 同上 | 障礙物保留到 `vehicle_height`（0.262 m）加上這個值，也就是 1.26 m |
| `distance_threshold` | 0.5 m | `config/localization/indoor/pointcloud_map_filter.param.yaml`（由 `localization_preset:=indoor` 載入） | 離地圖這麼近的點會被捨棄：地圖裡已有的東西永遠不會是障礙物 |

以 `config/` 開頭的路徑都位於 [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch) 之下。兩項地面設定都是 AutoSDV 對 Autoware 檔案的修改。若使用 Autoware 自己的值，只有 0.20 到 0.262 m 之間的點會留下，而在 car A 的模擬數位分身上，一個 1.7 m 高的箱子因此沒有被偵測到（見 AutoSDV 儲存庫的 [`docs/known-config-defects.md`]([[ autosdv_src ]]/docs/known-config-defects.md) 第 11 節）。降低地面門檻的代價，可能是在路緣或門檻前誤停；請留意。

**分群與追蹤。** 預設的 `lidar_only` 感知預設組態中，沒有能在這個尺度運作的神經網路偵測器：CenterPoint 是以全尺寸車輛車頂上的 LiDAR 訓練的。因此點雲群集本身會直接送進追蹤器，箱子到達規劃器時，是 `/perception/object_recognition/objects` 上一個類別為 `UNKNOWN` 的物件。該預設組態的註解說明了原因（`config/perception/preset/lidar_only_preset.yaml`）。

**停車。** 運動速度規劃器的 `obstacle_stop` 模組，會在車子將要掃過的帶狀區域中尋找物件：也就是車子的輪廓沿著軌跡掃過的範圍，兩側再各加上橫向裕度。對於這個區域內的物件，它會在物件前方 `stop_margin` 處放一個停止點，距離從車頭算起。它的設定在 `obstacle_stop.param.yaml`，位於這個資料夾：

```text
config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/
```

這些值是 Autoware 1.5.0 自己的。AutoSDV 為自己的車輛修改了七個規劃檔案（`autosdv_vehicle_description/config/planning/`，見其中的 [`README.md`]([[ autosdv_src ]]/README.md)），而障礙物的裕度不在其中：

| 參數 | 隨附值 | 意義 |
|---|---|---|
| `stop_planning.stop_margin` | 5.0 m | 車子停在物件前方多遠 |
| `stop_planning.terminal_stop_margin` | 3.0 m | 停止點靠近目標時的同一個距離；不可大於 `stop_margin` |
| `obstacle_filtering.lateral_margin.nominal.unknown` | 0.3 m | `UNKNOWN` 物件在輪廓旁多遠之內仍算在路徑上 |
| `obstacle_filtering.check_outside.unknown` | false | 帶狀區域之外的 `UNKNOWN` 物件會被忽略，絕不會被預測為切入 |
| `stop_planning.object_type_specified_params.unknown.limit_min_acc` | -1.2 m/s² | 模組為 `UNKNOWN` 物件規劃的最大煞車強度 |

它旁邊的 `obstacle_slow_down` 則完全忽略 `UNKNOWN` 物件（同一資料夾的 `obstacle_slow_down.param.yaml` 中 `obstacle_filtering.object_type.unknown: false`），所以車道旁的真實箱子既不會讓車子減速，也不會讓它停下。

**為什麼車子是停下，而不是繞過去。** Autoware 的靜態障礙物避讓（行為路徑規劃器）會讓路徑橫向移動以繞過停放的物件。在 1 m 的車道中，它對 `UNKNOWN` 物件的裕度加上可行駛區域，讓它沒有任何空間可用，於是 `obstacle_stop` 先行動。這只在模擬中量測過，參閱[窄車道規劃秘訣](../guides/customizing/planning-recipes.md#避障)中關於障礙物避讓的一節。

**第二道獨立的檢查。** 控制的自動緊急煞車（AEB）會讀取原始的障礙物點雲（`config/control/autoware_autonomous_emergency_braking/autonomous_emergency_braking.param.yaml` 中的 `use_pointcloud_data: true`），如果預測路徑會撞上點，就觸發緊急停車。在 `stop_margin` 為 5 m 時，規劃器早在 AEB 有理由行動之前就已讓車子停下。

## 步驟 2：模擬器預演

用你的地圖執行[第 13 章](13-ndt-lap.md)的 [RC 模擬器](../guides/rc-simulator.md)，並開啟物件辨識。預設情況下，模擬器會發佈空的物件清單，所以虛擬物件永遠到不了 `obstacle_stop`；這個參數會改變它：

```bash
just sim rc map:=$HOME/maps/corridor enable_object_recognition:=true
```

`$HOME/maps/corridor` 是[第 11 章](11-build-the-map.md)的地圖資料夾。模擬器載入的規劃檔案和車上相同，所以第 13 章那種只設一個目標的繞圈在這裡也行得通。有一點不同：3 km/h 的整體速限在這裡不會執行，所以車子會以你的 lanelet 的速限行駛。

1. 車子會出現在地圖原點，面向 +x。如果你的迴圈是朝另一個方向離開起點標記，請先在那裡設定 **2D Pose Estimate**。接著把 **2D Goal Pose** 設在起點後方 1 m 處，和第 13 章一樣。
2. 在第一段直線的車道上放一個 **2D Dummy Pedestrian**（或 **2D Dummy Car**），然後按 **Auto**。

車子應該會朝虛擬物件駛去，並在它前方大約 `stop_margin`（隨附值 5.0 m）處停下。

**看見停止點。** 模擬器的 RViz 版面已經會顯示它：在車子將要停下的位置，車道上會橫著出現一道牆，來自 *PlanningFactor(ObstacleStop)* 這個顯示項目。移動虛擬物件（用同一個工具拖曳，或放一個新的），看著牆跟著移動。車上使用的版面沒有這個顯示項目，請在那裡用 **Add**、**By topic** 加入，然後選擇這個 marker array：

```text
/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop/virtual_walls
```

接著問規劃器，是哪個模組讓車子停住：

```bash
ros2 topic echo /api/planning/velocity_factors
```

請記住它與真實箱子的兩點差異：虛擬的行人或車輛帶有類別，所以 `obstacle_slow_down` 也會對放在車道旁的虛擬物件有反應，對真實的 `UNKNOWN` 箱子則不會；而且它的輪廓是全尺寸用路人的大小。

!!! note "尚未量測"
    `enable_object_recognition` 還沒有在室內地圖上搭配虛擬物件試過。如果沒有出現停車，請檢查 `/perception/object_recognition/objects` 是否列出該虛擬物件（`ros2 topic echo --once`）。備用做法是在你的地圖上試試路徑規劃模擬器 `just sim planning map_path:=$HOME/maps/corridor`，物件辨識在那裡預設是開啟的。

## 步驟 3：偵測檢查

在車子開到箱子附近之前，先在車子靜止時檢查感知。把車放在迴圈上，然後：

1. **終端機 1：** 第 13 章的啟動指令，換成你的車的實例：

    ```bash
    just launch "vehicle_id:=car_b map_path:=$HOME/maps/corridor localization_preset:=indoor pose_source:=ndt use_ntrip:=false"
    ```

    然後設定 **2D Pose Estimate**，直到面板顯示 **Localization | Initialized**。地圖比對濾波器需要車子已完成定位：在那之前，牆也會是障礙物。
2. 不要設定目標。把箱子放在車道上，車子前方 2-3 m 處，離任何牆至少 0.5 m。
3. **終端機 2：**

    ```bash
    ros2 topic hz /perception/object_recognition/objects
    ros2 topic echo --once /perception/object_recognition/objects
    ```

    清單中會有一個代表箱子的物件：`classification` 的 `label: 0`（`UNKNOWN`）、在 `kinematics.initial_pose_with_covariance` 中以地圖座標系表示的位置，以及 `shape.dimensions` 中的尺寸。在 RViz 中，該物件會以標記顯示在箱子上。

如果清單是空的，請沿著管線往上游追，一次一個主題：

| 主題 | 它告訴你什麼 |
|---|---|
| `/perception/obstacle_segmentation/pointcloud` | 箱子的點通過了地面濾波與地圖比對 |
| `/perception/object_recognition/detection/objects` | 分群把它們變成了一個物件 |
| `/perception/object_recognition/tracking/objects` | 追蹤器保留了它 |

**LiDAR 從車子的高度能看見什麼。** 箱子必須在離地 0.10 到 1.26 m 的帶狀範圍內產生點，而且離地圖中的任何東西超過 0.5 m。如果你的地圖包含地板，箱子最低的部分會很靠近地板的點，也可能被地圖比對捨棄，所以高的箱子比扁的容易偵測。car B 與 C 的 Robin-W 看到的是前方 120° 的扇形，所以在車子旁邊或後方的箱子是看不見的。請量測你自己的極限，而不要相信某個尺寸：

- **距離**：把箱子沿著車道拿遠，記下物件在哪裡消失；
- **近端極限**：把它拿近車子，記下它又在哪裡消失；
- **高度**：試試更矮的箱子，找出能穩定回報的最小一個。

把這三個值記在你的紀錄裡；它們決定了箱子可以放得離轉角多近。

## 步驟 4：真實障礙物停車

選一段箱子前方至少有 8 m 車道的直線，讓車子能加速到定速，也讓 5 m 的 `stop_margin` 落在直線上；箱子離任何牆都要超過 0.5 m。

1. 在箱子 **還沒** 放上迴圈時，像第 13 章那樣開始：步驟 3 的啟動指令，接著在第二個終端機啟動錄製，然後設定 **2D Pose Estimate**：

    ```bash
    just map record --vehicle-id car_b --kind run --map $HOME/maps/corridor
    ```

    這份 bag `rosbags/run_<date>_<time>` 包含 LiDAR、軌跡、`/api/planning/velocity_factors` 與 `/api/fail_safe/mrm_state`。
2. 把箱子放到車道上選定的位置。在 RViz 中確認它顯示為物件。
3. 把 **2D Goal Pose** 設在起點後方約 1.0 m，和繞圈時一樣，然後按 **Auto**。
4. 車子沿迴圈行駛，到達直線，減速並停在箱子前方。如果車子離箱子 3 m 時還沒有減速，拿遙控器的人要立刻接手。
5. 用捲尺 **量測**：從車子的前保險桿到箱子的正面。
6. **只有在拿遙控器的人準備好時** 才把箱子拿走：規劃器不再看到任何東西擋路，車子會自己繼續前進。讓它跑完這一圈，或切換為手動。
7. 先用 Ctrl-C 停止錄製，再停止啟動指令。

做三次並寫下距離。預期它們接近 5.0 m 的 `stop_margin`，可能再多個幾十公分：在目標處，車子會因為縱向控制器的平順停車而提早約 0.3 m 停下（`autosdv_vehicle_description/config/planning/README.md`），為障礙物停車時也可能如此。在 car A 的模擬數位分身上，以 1.95 m/s 行駛時，`obstacle_stop` 在一個 1.7 m 高的箱子前方 10 m 處開始作用，車子停在離它 6.0 m 處（[`docs/guides/isaac-twin.md`]([[ autosdv_src ]]/docs/guides/isaac-twin.md)）。目前還沒有真實車輛的量測紀錄；你的數字會是你這台車的第一個。

在 3 km/h（0.83 m/s）下，以模組的 -1.2 m/s² 煞車約需 0.3 m，所以決定車子停在哪裡的是裕度，而不是煞車。

## 步驟 5：停車與橫向裕度

5 m 在市區街道上是一個車身的長度；對 1:10 的車來說，它幾乎是走廊的一整段，而箱子離轉角這麼近時，停止點可能會落在彎道裡。`obstacle_stop.param.yaml`（資料夾見步驟 1）中有兩個參數值得調校。從你的 clone 啟動的每一種車輛模型都會讀取這個檔案，模擬器也包括在內：

**`stop_margin`**（5.0 m）。分段降低它，例如 3.0、再 2.0、再 1.0，並在每個值重複步驟 4。`terminal_stop_margin` 與 `min_behavior_stop_margin`（3.0 m）不可大於 `stop_margin`，所以要一起降低：規劃秘訣在模擬器中使用的是 1.0 m 與 0.5 m。在量測到的停車距離接近你的定位誤差與 AEB 自身的作用範圍之前，就要停止降低：AEB 會與路徑上的點保持 `longitudinal_offset_margin`（1.0 m），當規劃器讓車子停在這個距離之內時，AEB 會觸發緊急停車，面板上會顯示 *MRM Behavior* 為 `emergency_stop`。

**`lateral_margin.nominal.unknown`**（0.3 m）。車寬是 0.333 m（`vehicle_info.param.yaml` 中的 `wheel_tread` 0.263 m 加上兩側各 0.035 m 的外伸），所以兩側各加 0.3 m 時，它檢查的帶狀區域約 0.93 m 寬：幾乎正好是一條 1 m 的車道。車道內的任何東西都會讓車子停下；剛好在車道外的箱子則不會。只有在有理由時才降低這個裕度，例如有一條狹窄通道，而你打算從某個物件旁邊通過；如果車子的追蹤誤差會讓它比裕度所假設的更靠近車道邊緣，則提高它。

每次編輯之後都要重新啟動；不需要重新建置。參數檔是在啟動時讀取的，而在規劃秘訣的測試中，對障礙物停車參數執行 `ros2 param set` 並沒有移動停止點。一次只改一個值，並保留每次執行的 bag，這樣你才能比較它們的 `/api/planning/velocity_factors`。

!!! warning "這不是調校"
    把裕度設得小到車子貼著箱子才停，或是為了不讓 AEB 打斷而把它關掉，都是在停用安全檢查。這個箱子是紙做的；下一個障礙物可能不是。

## 步驟 6（選做）：障礙物避讓

要讓車子橫向移動繞過箱子，需要更改靜態障礙物避讓模組的裕度，同時大幅降低 `stop_margin` 與障礙物停車的橫向裕度，讓停車不會擋住移動後的路徑。在 1 m 車道中以模擬量測、確實可行的值，以及其中的陷阱（目標前 20 m 內不會避讓，所以單一目標繞圈的最後一段不適用），都在[窄車道規劃秘訣](../guides/customizing/planning-recipes.md#避障)中關於障礙物避讓的一節。它們只在模擬中測試過；那裡的間隙約為 9 cm，真實車輛的定位誤差就可能把它吃掉。

![隨附值的停車與調校後的橫移](../figures/guides/customizing/avoid-shift.webp)

*取自規劃秘訣：使用隨附值時，車子停在 0.3 m 箱子前方 5 m 處（紅色）；使用調校後的值時，它會橫移並通過（綠色）。*

## 疑難排解

| 症狀 | 可能的原因或處理方式 |
|---|---|
| 箱子就在眼前，`/perception/object_recognition/objects` 上卻沒有物件 | 箱子離牆或其他地圖點不到 0.5 m，或低於 0.10 m；沿著步驟 3 的主題往上游找到第一個空的 |
| 牆與轉角顯示為物件 | 車子沒有完成定位，或地圖缺少那一段牆；參閱[第 11 章](11-build-the-map.md)與[第 12 章](12-localize-on-the-map.md) |
| 虛擬物件在模擬器中沒有任何作用 | 啟動 `just sim rc` 時沒有加上 `enable_object_recognition:=true`（步驟 2） |
| 車子撞上箱子 | 用遙控器停下它；下次執行前先檢查偵測（步驟 3），並確認感知預設組態是 `lidar_only`（預設）：只有它會把點雲群集交給追蹤器 |
| 車子有停，但離箱子遠大於 `stop_margin` | 箱子位於彎道起點，或停止點落在目標附近（`terminal_stop_margin`）；把箱子移到直線中段 |
| 在箱子前 *MRM Behavior* 顯示 `emergency_stop` | AEB 行動了：`stop_margin` 低於 AEB 保持的距離，或車子到達時太快；執行 `ros2 topic echo /api/fail_safe/mrm_state` |
| 車子在直線上無故停下 | 有只有感知看得見的物件：袋子、椅腳、車道旁的人；`ros2 topic echo /api/planning/velocity_factors` 會指名 `obstacle_stop`，RViz 的物件則顯示位置 |
| 拿走箱子後車子一直不繼續前進 | 另一個模組仍讓它停住；執行 `just tool preflight`，它會指出第一個未通過的檢查 |
| 編輯裕度沒有任何改變 | 堆疊沒有重新啟動，或你編輯的是 `/opt/autoware` 之下的副本，而 AutoSDV 不會讀取它 |

## 成果

這台車現在做到了主線教學一開始想達成的事：它以自己的地圖定位、在自己的車道上規劃、自行駛完迴圈，並為擋路的東西停下，全部使用 Autoware 的內建模組與你能閱讀和更改的參數。[第 15 章](15-integration-test.md)會在模擬器中，以一條四階段賽道把這一切放在一起測試。

接下來，[客製化 AutoSDV](../guides/customizing/index.md) 說明如何更改堆疊本身：各項設定與它們的來源、為不肯行駛的車子除錯、接上你自己的感知或姿態估測器，以及在窄車道中關於速度、迴轉、停車與避讓的規劃秘訣。附加的[第 16 章](16-aruco-waypoint-pursuit.md)則離開 Autoware 的內建規劃：它以 ArUco 標記定位，並用純追蹤（pure pursuit）跟隨路徑點。
