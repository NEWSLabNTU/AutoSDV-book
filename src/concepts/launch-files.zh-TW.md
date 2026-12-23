<!--
Translation Metadata:
- Source file: launch-files.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 啟動檔與設定

一道指令就啟動整個駕駛系統：`just launch vehicle_id:=car_b`。它的背後是一個進入點啟動檔、每個 Autoware 組件各一個的啟動檔，以及儲存庫中四個地方的設定。本頁是這些檔案的地圖，讓你在更改任何東西之前知道該看哪裡。

它假設你已具備 ROS 2 launch 的基礎（啟動檔、引數、參數、替換）；ROS 2 教學有介紹這些：[Launch](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html)、[Substitutions](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Substitutions.html)、[Parameters](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html)。

## 進入點：`autosdv_launch`

執行 AutoSDV 的每一種方式都從同一個套件開始：[`src/launcher/autosdv_launch`]([[ autosdv_src ]]/src/launcher/autosdv_launch)。它的 `launch/` 資料夾存放進入點檔案：

| 進入點啟動檔 | 啟動什麼 | 由誰使用 |
|---|---|---|
| `autosdv.launch.yaml` | 車上的完整堆疊 | `just launch vehicle_id:=...` |
| `logging_simulator.launch.yaml` | 由 rosbag 供應資料的完整堆疊，沒有驅動程式，也沒有車輛 | `just coss logging-sim`，[第 3 章](../tutorial/03-logging-simulation.md) |
| `planning_simulator.launch.xml` | 規劃與控制，搭配簡單的車輛模型 | `just sim planning`，[第 2 章](../tutorial/02-planning-simulation.md) |
| `mapping.launch.xml` | 只有車上的感測器，用於建圖行駛 | `just map stack`，[第 11 章](../tutorial/11-build-the-map.md) |
| `waypoint_follow.launch.xml`、`waypoint_follow_bench.launch.xml` | AutoSDV 自己的路徑點堆疊，分別在車上與電腦上 | `just waypoint stack` 與 `bench`，[附加功能章節](../tutorial/16-aruco-waypoint-pursuit.md) |

`just launch` 以你的參數執行 `play_launch launch autosdv_launch autosdv.launch.yaml`（[為什麼用 play_launch](../tutorial/06-play-launch.md)）。

!!! note "兩個名為 `logging_simulator` 的檔案"

    重播的進入點是 `.yaml`。它旁邊的 `logging_simulator.launch.xml` 是 Autoware 的版本，屬於[下文](#組件啟動檔)所述複本的一部分。它不認識 AutoSDV 的感測器。

## 啟動樹

![just launch 啟動的內容：autosdv.launch.yaml 的 include 樹](../figures/diagrams/launch-tree.webp)

`autosdv.launch.yaml` 由上往下讀取：

1. **車輛。**`vehicle_id` 選定 `individual_params/config/<vehicle_id>/` 與其中的 `autosdv.preset.yaml`，後者設定該車的預設值（感測器組合、車輛與感測器模型、GNSS）。
2. **預設組態。**`perception_preset` 與 `localization_preset` 各自引入一個參數預設值的小檔案（[預設組態](../guides/presets.md)）。
3. **組件。**`autoware.launch.xml` 為每個 Autoware 組件引入一個啟動檔。
4. **AutoSDV 加入的部分。**速限（`use_speed_limit`，預設開啟）與系統監控。

在命令列另有指定之前，每個值都只是預設值：`just launch "vehicle_id:=car_b pose_source:=ndt"` 優先於該車的預設組態與每一個檔案。

## 組件啟動檔

Autoware 以名為 `tier4_<component>_component.launch.xml` 的檔案啟動每個組件，這些檔案來自它的啟動套件 `autoware_launch`。AutoSDV 帶有整個套件的複本：`autosdv_launch/launch/` 與 `autosdv_launch/config/` 在相同的路徑上有相同的檔案。所以，若要找出是什麼啟動了某個組件，或由哪個檔案設定它，請看 `autosdv_launch`；[Autoware 文件](https://autowarefoundation.github.io/autoware-documentation/main/)描述的是同樣的配置方式。

- **AutoSDV 的修改都有標記。**修改過的檔案以一行註解開頭，寫明 Autoware 的檔案與修改內容。[`scripts/launch/diff-autoware-launch.sh`]([[ autosdv_src ]]/scripts/launch/diff-autoware-launch.sh) 會列出修改過、未修改與新增的檔案。
- **組件背後的節點是 Autoware 的。**每個組件檔案都引入一個來自 `/opt/autoware/1.5.0` 的套件，例如 `tier4_planning_launch`。定位是例外：`tier4_localization_launch` 是 AutoSDV 的，位於 [`src/localization/`]([[ autosdv_src ]]/src/localization)，因為它加入了 `cuda_ndt` 與 `mcl`。
- **車輛的硬體以名稱接入。**Autoware 以 `<sensor_model>_launch` 尋找感測器套件，以 `<vehicle_model>_launch` 尋找車輛；AutoSDV 的是 `autosdv_sensor_kit_launch` 與 `autosdv_vehicle_launch`，由該車的預設組態選定。
- **規劃的數值跟隨車輛。**對七個規劃檔，規劃組件會先查看車輛的描述套件 `autosdv_vehicle_description/config/planning/`，找不到才用 `autosdv_launch/config/planning/`。前者存放的是適合無法倒車的小型車的數值。只要 `vehicle_model` 是 `autosdv_vehicle` 就會套用：在每台車上與每種模擬器中都是如此。

## 設定的位置

![AutoSDV 的設定存放在哪裡](../figures/diagrams/config-map.webp)

| 位置 | 存放 | 何時更改 |
|---|---|---|
| **1** `individual_params/config/<vehicle_id>/` | 各車之間所有的差異：預設組態、感測器校正、IMU 偏差、ESC 與伺服的 PWM 點、速度調校 | 你量測了這台車：[第 9 章](../tutorial/09-drive-the-vehicle.md)、[第 10 章](../tutorial/10-lidar-camera-calibration.md) |
| **2** `autosdv_sensor_kit_launch` | 每種感測器組合啟動哪些驅動程式、驅動程式設定、感測器座標系 | 你新增或重新設定感測器：[新增感測器](../guides/sensor-integration/adding-sensor.md) |
| **3** `autosdv_vehicle_launch` | 車輛介面、所有車輛共用的預設值、車輛的尺寸、適合這種大小的車的規劃數值 | 硬體改變，而不是只有某一台車改變；或你在調校[規劃](../guides/customizing/planning-recipes.md) |
| **4** `autosdv_launch/config/` | 每個 Autoware 組件的設定：預設組態、NDT、規劃、控制、系統 | 你在調校堆疊：[設定的解析順序](../guides/customizing/settings.md) |
| **5** `/opt/autoware/1.5.0/` | Autoware 本身：節點、它們的啟動套件，以及複製到位置 4 的檔案的原始版本 | 永遠不要：請更改位置 4 的複本 |

各車資料夾與兩個硬體套件都是 git 子模組；位置 4 則在 AutoSDV 儲存庫本身之中。

## 啟動解析

不要猜測以哪個檔案或數值為準。請解析啟動，而不執行任何東西：

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=car_b pose_source:=mcl -o ./tmp/resolved.yaml
```

輸出會列出每個將要啟動的節點，以及它會得到的每個參數檔。`ros2 launch autosdv_launch autosdv.launch.yaml --show-args` 則列出進入點檔案接受的參數。

## 編輯與重新建置

工作區以 `--symlink-install` 建置，所以 `install/` 連結到你的原始檔：

- **編輯既有的** `.yaml`、`.xml` 或 `.py` 會在下次啟動時生效，不需重新建置。
- **新增檔案**（預設組態、設定檔的複本）需要 `just build` 來建立它的連結。在那之前 ROS 看不到它。

## 組件容器

Autoware 把許多節點載入共用的行程，也就是**組件容器**，讓點雲在同一個行程內傳遞，而不是經過網路（[ROS 2：composition](https://docs.ros.org/en/humble/Tutorials/Intermediate/Composition.html)）。這在 AutoSDV 中有兩個後果：

- 以 PID 終止啟動指令，會讓容器成為孤兒繼續執行，仍然佔用記憶體與 GPU。請改為終止整個行程群組（`play_launch` 會這麼做）。
- CUDA 點雲管線*要求*它的各階段位於同一個容器，因為它們彼此交付的是 GPU 指標，而不是資料。見 [CUDA 前處理鏈](../guides/sensor-integration/lidar.md#前處理鏈)。

## 接下來

- [執行時檢視](inspecting.md)：既然它已經在執行了
- [Autoware 管線與主題名稱](autoware-conventions.md)：主題名稱的意義
- [在車上執行](../running/on-the-vehicle.md)：每一個啟動參數
