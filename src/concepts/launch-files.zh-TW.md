<!--
Translation Metadata:
- Source file: launch-files.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 啟動檔與設定

`just launch vehicle_id:=my_car` 以一個進入點啟動檔、每個 Autoware 組件各一個的啟動檔，以及儲存庫中四個地方的設定，啟動整個駕駛系統。本頁是這些檔案的地圖。它假設你已具備 ROS 2 launch 的基礎：[Launch](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html)、[Substitutions](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Substitutions.html)、[Parameters](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html)。

## 進入點：`autosdv_launch`

執行 AutoSDV 的每一種方式都從 [`src/launcher/autosdv_launch`]([[ autosdv_src ]]/src/launcher/autosdv_launch) 開始，它的 `launch/` 資料夾存放進入點檔案：

| 進入點啟動檔 | 啟動什麼 | 由誰使用 |
|---|---|---|
| `autosdv.launch.yaml` | 車上的完整堆疊 | `just launch vehicle_id:=...` |
| `logging_simulator.launch.yaml` | 由 rosbag 供應資料的完整堆疊 | `just coss logging-sim`，[第 3 章](../tutorial/03-logging-simulation.md) |
| `planning_simulator.launch.xml` | 規劃與控制，搭配簡單的車輛模型 | `just sim planning`，[第 2 章](../tutorial/02-planning-simulation.md) |
| `mapping.launch.xml` | 只有感測器，用於建圖行駛 | `just map stack`，[第 11 章](../tutorial/11-build-the-map.md) |
| `waypoint_follow.launch.xml`、`waypoint_follow_bench.launch.xml` | AutoSDV 的路徑點堆疊，分別在車上與電腦上 | `just waypoint stack` 與 `bench`，[第 16 章](../tutorial/16-aruco-waypoint-pursuit.md) |

`just launch` 以你的參數執行 `play_launch launch autosdv_launch autosdv.launch.yaml`（[為什麼用 play_launch](../tutorial/06-play-launch.md)）。

!!! note "兩個名為 `logging_simulator` 的檔案"

    重播的進入點是 `.yaml`。它旁邊的 `.xml` 是 Autoware 的版本，屬於[下文](#組件啟動檔)所述複本的一部分，不認識 AutoSDV 的感測器。

## 啟動樹

![just launch 啟動的內容：autosdv.launch.yaml 的 include 樹](../figures/diagrams/launch-tree.webp)

`autosdv.launch.yaml`，由上往下：

1. **車輛。**`vehicle_id` 選定 `individual_params/config/<vehicle_id>/` 與其中的 `autosdv.preset.yaml`，後者設定該車的預設值（感測器組合、車輛與感測器模型、GNSS）。
2. **預設組態。**`perception_preset` 與 `localization_preset` 各自引入一個參數預設值的小檔案（[預設組態](../guides/presets.md)）。
3. **組件。**`autoware.launch.xml` 為每個 Autoware 組件引入一個啟動檔。
4. **AutoSDV 加入的部分。**速限（`use_speed_limit`，預設開啟）與系統監控。

命令列優先於該車的預設組態與每一個檔案：`just launch "vehicle_id:=my_car pose_source:=ndt"`。

## 組件啟動檔

Autoware 以來自其啟動套件 `autoware_launch` 的 `tier4_<component>_component.launch.xml` 啟動每個組件。AutoSDV 帶有整個套件的複本，在 `autosdv_launch/launch/` 與 `autosdv_launch/config/` 下以相同路徑存放相同檔案，所以要找啟動或設定某個組件的檔案，請看那裡；[Autoware 文件](https://autowarefoundation.github.io/autoware-documentation/main/)描述的是同樣的配置方式。

- **修改都有標記。**修改過的檔案以一行註解開頭，寫明 Autoware 的檔案與修改內容；[`scripts/launch/diff-autoware-launch.sh`]([[ autosdv_src ]]/scripts/launch/diff-autoware-launch.sh) 會列出修改過、未修改與新增的檔案。
- **節點是 Autoware 的。**每個組件檔案都引入一個來自 `/opt/autoware/1.5.0` 的套件，例如 `tier4_planning_launch`，定位除外：`tier4_localization_launch` 是 AutoSDV 的，位於 [`src/localization/`]([[ autosdv_src ]]/src/localization)，加入了 `cuda_ndt` 與 `mcl`。
- **硬體以名稱接入。**Autoware 載入 `<sensor_model>_launch` 與 `<vehicle_model>_launch`；該車的預設組態選定 `autosdv_sensor_kit_launch` 與 `autosdv_vehicle_launch`。
- **規劃的數值跟隨車輛。**對七個規劃檔，規劃會先查看 `autosdv_vehicle_description/config/planning/`（適合無法倒車的小型車的數值），再查看 `autosdv_launch/config/planning/`。只要 `vehicle_model` 是 `autosdv_vehicle`，前者就會套用：在每台車上與每種模擬器中都是如此。

## 設定的位置

![AutoSDV 的設定存放在哪裡](../figures/diagrams/config-map.webp)

| 位置 | 存放 | 何時更改 |
|---|---|---|
| **1** `individual_params/config/<vehicle_id>/` | 各車之間的差異：預設組態、感測器校正、IMU 偏差、ESC 與伺服的 PWM 點、速度調校 | 你量測了這台車：[第 9 章](../tutorial/09-drive-the-vehicle.md)、[第 10 章](../tutorial/10-lidar-camera-calibration.md) |
| **2** `autosdv_sensor_kit_launch` | 各感測器組合的驅動程式、驅動程式設定、感測器座標系 | 你新增或重新設定感測器：[新增感測器](../guides/sensor-integration/adding-sensor.md) |
| **3** `autosdv_vehicle_launch` | 車輛介面、所有車輛共用的預設值、尺寸、適合這種大小的規劃數值 | 硬體改變；或你在調校[規劃](../guides/customizing/planning-recipes.md) |
| **4** `autosdv_launch/config/` | 每個 Autoware 組件的設定 | 你在調校堆疊：[設定的解析順序](../guides/customizing/settings.md) |
| **5** `/opt/autoware/1.5.0/` | Autoware 本身，包括位置 4 檔案的原始版本 | 永遠不要：請更改位置 4 的複本 |

各車資料夾與兩個硬體套件都是 git 子模組；位置 4 則在 AutoSDV 儲存庫本身之中。

## 啟動解析

不要猜測以哪個檔案或數值為準；解析啟動而不執行它：

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=my_car pose_source:=mcl -o ./tmp/resolved.yaml
```

輸出會列出每個節點及它會得到的參數檔。`ros2 launch autosdv_launch autosdv.launch.yaml --show-args` 則列出進入點檔案的參數。

## 編輯與重新建置

工作區以 `--symlink-install` 建置，所以編輯既有的 `.yaml`、`.xml` 或 `.py` 會在下次啟動時生效。**新增**的檔案（預設組態、設定檔的複本）要先 `just build`，ROS 才看得到。

## 組件容器

Autoware 把許多節點載入共用的行程，也就是**組件容器**，讓點雲留在同一個行程內（[ROS 2：composition](https://docs.ros.org/en/humble/Tutorials/Intermediate/Composition.html)）。兩個後果：

- 以 PID 終止啟動，會讓容器成為孤兒繼續執行，佔用記憶體與 GPU。請改為終止整個行程群組（`play_launch` 會這麼做）。
- CUDA 點雲的各階段*必須*共用一個容器，因為它們傳遞的是 GPU 指標而不是資料（[CUDA 前處理鏈](../guides/sensor-integration/lidar.md#前處理鏈)）。

## 接下來

- [執行時檢視](inspecting.md)
- [Autoware 管線與主題名稱](autoware-conventions.md)
- [在車上執行](../running/on-the-vehicle.md)：每一個啟動參數
