<!--
Translation Metadata:
- Source file: 04-behind-the-recipe.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 4. 啟動層次

`just demo run` 做的事一樣都沒給你看。本頁一層一層把它打開，因為出問題時，你會需要執行壞掉那層底下的那一層：

1. **一個 recipe**：`just demo run`，它呼叫
2. **一個啟動執行器**：`play_launch launch …` 或 `ros2 launch …`，兩者擇一，參數相同，在
3. **一切都需要的環境**之中執行：`source …/setup.bash`。

## 第 3 層：環境

在最底下，永遠是那兩行：

```bash
source /opt/autoware/1.5.0/setup.bash   # ROS 2 Humble 與 Autoware
source install/setup.bash               # AutoSDV 工作空間
```

`just` recipe 在內部載入這兩行，所以它們在 `ros2` 不在 `PATH` 上的終端機裡也能用，而在同一個終端機手動執行的指令則不行。「command not found」或「package not found」就是這一層；參閱[環境設定](../concepts/environment.md)。

## 第 2 層：啟動執行器

啟動執行器讀取啟動檔並啟動其中的節點。兩者可以互換：`play_launch` 取代 `ros2 launch`，而不是疊在它上面執行。兩者都接受已安裝的套件、其中的啟動檔，然後是 `name:=value` 參數（參閱[啟動檔與設定](../concepts/launch-files.md)）：

```bash
play_launch launch autosdv_launch logging_simulator.launch.yaml   # 本書的選擇
ros2 launch        autosdv_launch logging_simulator.launch.yaml   # 官方的執行器
```

### `play_launch`

它會乾淨地關閉整個堆疊，並加上 `http://127.0.0.1:8080` 的網頁介面、每個行程的 CPU／記憶體／GPU 監控，以及 `/diagnostics` 收集。它是**我們自己的軟體**；[第 6 章](./06-play-launch.md)說明它何時可能與 `ros2 launch` 不同。

它也能在不執行的情況下解析一次啟動：

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=sim pose_source:=mcl -o ./tmp/resolved.yaml
```

它會寫出這次啟動*將會*啟動的每個節點，與它們*將會*取得的每個參數。當某個參數似乎沒有作用時，它能告訴你參數有沒有到達節點。`vehicle_id:=sim` 指的是模擬的標稱車，每台機器上都有；在真實車輛上則傳入你自己的實例（[教學 8](08-bring-up-sensors.md#步驟-2各車的感測器設定)）。

### `ros2 launch`

官方實作，懷疑 `play_launch` 時就切換過去。AutoSDV 把多數節點以**可組合節點**的形式跑在容器行程內，以 PID 殺掉 `ros2 launch` 會留下那些容器繼續執行，仍佔著記憶體與 GPU。請改為殺掉**行程群組**：

```bash
ros2 launch autosdv_launch logging_simulator.launch.yaml &
LAUNCH_PID=$!
# ... 測試中 ...
kill -- -$(ps -o pgid= -p $LAUNCH_PID | tr -d ' ')
```

然後確認：

```bash
ros2 node list    # 應為空
```

## 第 1 層：`just` recipe

```bash
just demo run
```

recipe 位於 [`demo/justfile`]([[ autosdv_src ]]/demo/justfile)，它呼叫 [`demo/scripts/run-coss-ndt.sh`]([[ autosdv_src ]]/demo/scripts/run-coss-ndt.sh)。它的核心是：

```bash
play_launch launch --web-addr 0.0.0.0:8081 \
    autosdv_launch logging_simulator.launch.yaml \
    pose_source:=$POSE_SOURCE \
    map_path:=$MAP \
    use_gnss:=false \
    rviz:=$RVIZ
```

外圍是[第 1 章](./01-first-run.md#執行示範)列出的編排。有兩個步驟讓結果可重現，也正是手動操作時容易弄錯的：它等待 `ndt_scan_matcher` *出現*，而不是等一個猜出來的秒數；並在重播第 8 秒植入一個已知姿態。

### 手動重現

```bash
# 終端機 1
source /opt/autoware/1.5.0/setup.bash && source install/setup.bash
play_launch launch autosdv_launch logging_simulator.launch.yaml \
  pose_source:=cuda_ndt use_gnss:=false

# 終端機 2：等地圖載入完成後
source /opt/autoware/1.5.0/setup.bash && source install/setup.bash
ros2 bag play data/rosbags/outdoor_20251226_153115 --clock

# 終端機 3：植入姿態，或在 RViz 中點 2D Pose Estimate
python3 demo/scripts/seed_initialpose.py
```

同樣的系統，只是少了等待、錄製與量測。

## `just` recipe 參考

| Recipe | 包裝的是 |
|---|---|
| `just build` | `colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --cargo-args --release` |
| `just launch` | `play_launch launch --web-addr 0.0.0.0:8081 autosdv_launch autosdv.launch.yaml`（在沒有 `$DISPLAY` 時另加 `rviz:=false`） |
| `just coss logging-sim` | 同上，但用 `logging_simulator.launch.yaml`、COSS 地圖，以及不需要 GPU 的那兩個參數 |
| `just coss planning-sim` | `play_launch launch autosdv_launch planning_simulator.launch.xml`，搭配 COSS 地圖與 AutoSDV 的車輛與感測器模型 |
| `just demo stop` | 殺掉堆疊的行程群組 |

注意 `just launch` 會把網頁介面移到 **8081**，而不是 `play_launch` 的 8080，並在 `$DISPLAY` 未設定時靜默關閉 RViz。給 recipe 的參數要放進單一個加引號的字串，這是 `just` 的要求：

```bash
just launch "vehicle_id:=my_car pose_source:=ndt launch_perception:=false"
```

## 層次選擇

- **日常工作**：用 `just` recipe，比較短，而且帶有重要的旗標。
- **任何不尋常的事**（新的參數組合、其他啟動檔、除錯）：直接用 `play_launch launch`。
- **當你懷疑 `play_launch` 本身時**：把同一道指令換成 `ros2 launch`。參閱[第 6 章](./06-play-launch.md)。

**接下來：** [5. 地圖與 Rosbag 資料](./05-map-and-rosbag.md)，看你一直在重播的資料是什麼。
