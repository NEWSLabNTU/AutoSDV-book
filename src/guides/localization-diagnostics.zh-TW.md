<!--
Translation Metadata:
- Source file: localization-diagnostics.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 定位診斷

`ros2 topic hz` 只說明主題正在發佈，而不說明上面的姿態是對的；定位典型的失敗，正是一套自信地發佈錯誤姿態的系統。

AutoSDV 在 [`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization) 中提供十九個腳本，另有兩個在 `mapcheck/` 子目錄下，回答 `ros2` 無法回答的問題。本頁說明每個腳本回答哪個問題；拿到答案後要做什麼，見 [NDT 調校](./ndt-tuning.md)。

## 使用方式

每個腳本都需要 ROS 環境與工作空間在路徑上：

```bash
source scripts/env.sh
python3 scripts/testing/localization/check_ndt_activated.py
```

即時工具訂閱執行中的系統：先啟動系統，再在另一個終端機執行。離線工具讀取已記錄的執行目錄，不需要任何東西在跑。

!!! note "撰寫本頁時並未實際執行"

    以下對腳本行為的描述讀自它們的原始碼，而非實際工作階段。檔名、選項與主題名稱都已對照
    程式樹驗證。

部分數值腳本會在 import numpy 之前以 `PYTHONNOUSERSITE=1` 重新 exec 自己，這是刻意的：`~/.local` 中的 numpy 會遮蔽 apt 的 numpy，而 apt 的 scipy 與 matplotlib 是對著後者建置的，此時的 import 錯誤讀起來像 scipy 的 bug。你不需要做任何事；這只說明行程為何替換自己。

## 匹配器啟用檢查

```bash
python3 scripts/testing/localization/check_ndt_activated.py --timeout 20
```

`ndt_scan_matcher` 為 ACTIVATED 時離開碼為 0，否則為 1，並在可能時印出原因，讓測試框架可以據此把關。

它排在第一，因為這個失敗會隱藏起來。`is_activated_` *只*由 trigger service 寫入。若初始化先丟出例外（沒有 `map` 到 `pose.frame_id` 的 TF、地圖未載入、尚未接受任何掃描），NDT 會被閂在關閉狀態且不會重試，而 EKF 繼續推算、`/localization/kinematic_state` 以 40 Hz 運行，車輛照樣在地圖上移動。

「尚未接受任何掃描」有自己的陷阱：當感測器到 `base_link` 的轉換失敗，或掃描的最大點距離小於 `sensor_points.required_distance`（10 m）時，掃描回呼會在登記點雲之前就返回。短距或無法轉換的掃描會靜默地餓死初始化。

## 即時診斷

| 腳本 | 它回答的問題 |
|---|---|
| `check_ndt_activated.py` | 匹配器有被啟用嗎，而不只是活著？ |
| `ndt_quality_report.py` | 姿態好嗎：散布、yaw 步進、init-to-result、執行時間？ |
| `ndt_alignment_report.py` | 掃描真的貼在地圖上嗎，逐點來看？ |
| `ndt_timeseries.py` | 定位撞牆時，是哪個訊號先動的？ |
| `check_imu_velocity.py` | 建構先驗的那兩個訊號值得信任嗎？ |
| `monitor_localization.py` | 此刻 GNSS 姿態與 NDT 姿態差多遠？ |
| `monitor_gps.py` | GNSS 有可用的定位嗎，它把我們放在地圖的哪裡？ |
| `check_map_bounds.py` | 我們到底在不在已建圖的區域內？ |
| `log_localization_data.py` | 把 GNSS 與定位記成 CSV 供日後分析。 |
| `launch_monitors.sh` | 三個監看工具一次啟動，開在 tmux 工作階段裡。 |

### `ndt_quality_report.py`：姿態品質

```bash
python3 scripts/testing/localization/ndt_quality_report.py --seconds 120 --label res2.0
```

在一段時間窗內記錄，並印出 NDT *不*據以把關的指標：

- **散布**：每幀相對於局部平滑路徑的偏離；對著靜態地圖抖動的姿態即使分數好也是錯的。
- **yaw 步進**：相鄰影格間的航向變化；大跳動就是被平均分數抹平的翻轉與滑移失敗。
- **init to result**：NDT 每幀把先驗搬多遠。小而穩定代表先驗良好；大或持續增長代表先驗過期，是融合問題而非參數。
- **執行時間**，讓準確但對 Orin 太慢的設定現形。

它刻意省略 NVTL：NVTL 不論姿態如何都偏好粗體素與窄 crop box，而本專案的調校研究在改以姿態品質重新量測後，兩個主要結論都反轉了。見 [NDT 調校](./ndt-tuning.md#nvtl-作為收斂門檻)。

### `ndt_alignment_report.py`：掃描對地圖殘差

```bash
python3 scripts/testing/localization/ndt_alignment_report.py --seconds 60
```

以目前發佈的姿態把每份掃描轉進地圖座標系，量測每個點到最近地圖點的距離。這個殘差就是「對齊」的意義，而且不同於 NVTL，它不是由受質疑的估計器產生的，所以能分辨「在地圖上」與「自信地在地圖的錯誤位置上」。

靜止與行進的影格分開回報：前者說明初始收斂是否成功，後者說明追蹤是否維持。選項：`--map`（預設 COSS 地圖）、`--topic`、`--max-radius`、`--label`。

### `ndt_timeseries.py`：訊號時間序列

```bash
python3 scripts/testing/localization/ndt_timeseries.py --seconds 300 -o tmp/ndt
```

寫出 `tmp/ndt.csv` 與 `tmp/ndt.png`，用來找出定位失敗時*哪個*訊號先動。它繪出：

- `iteration_num`：碰到 `max_iterations` 代表最佳化器在收斂前就用完預算，是最早的誠實警訊。
- NVTL 與 TP，作為相對於其門檻的趨勢，絕不當作絕對品質。
- `initial_to_result_distance`：跳動代表先驗與掃描不一致，如追蹤錯誤的轉彎。
- `skipping_publish_num`：連續被拒絕的結果。超過上限 NDT 會停用，EKF 便靜默推算。
- 底下疊上 yaw 速率與速度，把發散與造成它的動作對齊。

全部以模擬時鐘標記，所以 x 軸與 bag 時間以及同一次重播記錄的其他資料一致。

### `check_imu_velocity.py`：先驗輸入稽核

```bash
python3 scripts/testing/localization/check_imu_velocity.py --seconds 200
```

EKF 的先驗是基於 IMU 與 `VelocityReport` 的陀螺儀里程；當 `initial_to_result_distance` 行進時大、停車時小，問題就在這裡。它檢查三種出錯方式：

- **座標。** IMU 是否為 REP-103 機體軸（x 向前、y 向左、z 向上）？停車時，水平的 REP-103 IMU 回報的 az 接近 +9.81，任何正負號或軸對調都會現形。yaw 速率必須與姿態共用正負號慣例，否則每個轉彎都積分反了。
- **尺度。** 在 NDT 仍在追蹤的時間窗內積分每個訊號，並與地圖給出的姿態比較，以比值回報：1.00 正確，0.90 代表車輛實際比輪子說的多移動 11 %。幾個百分點在單次掃描中看不出來，卻會在一個轉彎中把先驗拖後一公尺。
- **品質。** 靜止時的陀螺儀偏差與雜訊、發佈頻率與缺口；下陷的頻率會讓 EKF 外插。

比較使用收斂中的 NDT 姿態而非 EKF 輸出，因為 EKF 位於受測訊號的下游，會掩蓋共同誤差。`--raw-topic` 跟隨 `imu_source`。

### GNSS 監看

```bash
python3 scripts/testing/localization/monitor_gps.py           # 定位品質、地圖座標
python3 scripts/testing/localization/monitor_localization.py  # GNSS 姿態 vs NDT 姿態 vs 融合狀態
python3 scripts/testing/localization/check_map_bounds.py      # 我們在地圖內嗎？
./scripts/testing/localization/launch_monitors.sh             # 三個一起，開在 tmux
```

`monitor_gps.py` 顯示原始經緯度與高度、回報的精度與地圖座標；`monitor_localization.py` 顯示 GNSS 與 NDT 之間的 2D 距離、高度差與航向差；`check_map_bounds.py` 顯示點雲地圖的範圍與目前位置離邊緣多遠。`log_localization_data.py` 把同樣的訊號記成 CSV。

在把 GNSS 當作參照*之前*先確立其品質；沒有 RTK 的消費級 GNSS 只是粗略的初始化種子。

## 自動姿態種子

調校要比較同一份錄製檔的多次執行，而手動放置的初始姿態會讓每次起點略有不同，這個差異看起來像參數差異。

```bash
# 一次就好：在 RViz 中放置姿態，等 NDT 穩定，然後擷取它
python3 scripts/testing/localization/capture_initial_pose.py COSS

# 之後每次執行
python3 scripts/testing/localization/set_initial_pose.py COSS
```

姿態寫入 `data/initial_poses/<name>.yaml`，取自 NDT 收斂且 EKF 穩定之後的 `/localization/kinematic_state`，而非原始點擊。檔案會記錄其來源，因為兩者存檔後看起來一樣：在路徑規劃模擬下，它是被當作真值回報的點擊；在重播下，它是 NDT 與地圖的一致結果。兩者都能當種子，只有後者是量測。

`set_initial_pose.py` 呼叫 `/localization/initialize`，也就是 RViz 的 2D Pose Estimate 經由 ADAPI 轉接器到達的服務。直接發佈 `/initialpose3d` **不會**初始化 Autoware：`pose_initializer` 發佈那個主題而非監聽它。方法是 AUTO 而非 DIRECT，所以 NDT 會對著地圖精修擷取的姿態：是種子，不是斷言。選項：擷取時有 `--settle` 與 `--max-drift`，重放時有 `--timeout`。

## 離線執行分析

```bash
scripts/testing/localization/run-ndt-replay.sh <label>
POSE_SOURCE=ndt scripts/testing/localization/run-ndt-replay.sh builtin
```

讓 COSS 錄製檔重播通過一個姿態估計器，並記錄區分初始化失敗與追蹤失敗所需的一切：所有 NDT 診斷主題寫進 rosbag、完整的啟動輸出，以及供交叉核對的 `/diagnostics`、GNSS、EKF 與運動狀態，輸出到 `tmp/ndt-replay/<label>_<timestamp>/`。錄製檔前 115.7 s 停著、最後 41.3 s 行駛，所以一次執行涵蓋兩個階段。各節點的輸出在 `play_log/latest/node/<name>/`；也要讀*其他*節點的 log。

`just demo run` 以同樣的概念包裝了資料下載、姿態種子與指標報告，把執行寫到 `tmp/demo-runs/`，供 `just demo report`、`just demo compare` 與 `just demo list-runs` 使用。

| 腳本 | 它回答的問題 |
|---|---|
| `summarize_ndt_run.py` | 單次執行的診斷，拆成初始化與追蹤兩階段。 |
| `compare_ndt_runs.py` | 多次執行並排：散布、yaw 抖動、預測誤差、分數。 |
| `ndt_yaw_bias.py` | 有沒有一個恆定的航向偏移，也就是安裝校正誤差？ |
| `ndt_benchmark_report.py` | 兩個匹配器做的是同樣的工作嗎，誰比較快、比較省？ |
| `export_ndt_frames.py` | 匯出確切的（掃描、先驗）對，供離線比較匹配器。 |
| `tegrastats_summary.py` | 在 Jetson 上的 GPU 忙碌度、電軌功率與 CPU 負載。 |
| `mapcheck/map_coverage.py` | 地圖到底有沒有延伸到 crop box 那麼遠？ |
| `mapcheck/map_agreement.py` | 有覆蓋的地方吻合嗎，而不吻合是地圖的問題還是樹葉的問題？ |

### `summarize_ndt_run.py` 與 `compare_ndt_runs.py`

```bash
python3 scripts/testing/localization/summarize_ndt_run.py <run_dir>
python3 scripts/testing/localization/compare_ndt_runs.py a=<run_dir> b=<run_dir>
python3 scripts/testing/localization/compare_ndt_runs.py --row a=<run_dir>   # 一行 TSV
```

初始化與追蹤的拆分是摘要中資訊量最大的部分。停車時每份掃描都與上一份相似，匹配很容易；行進時同樣的工作約花兩倍，勉強夠用的機器會在那裡失敗，而不是在啟動時。讀取一次執行要掃描數 GB 的 rosbag，所以 `--row` 讓多次執行可以同時擷取，`just demo compare` 就是這樣做的。

### `ndt_yaw_bias.py`：航向與對地航跡角

```bash
python3 scripts/testing/localization/ndt_yaw_bias.py label=<run_bag_dir>
```

直線行駛時航向等於航跡角；恆定的差值是 `base_link` 與 NDT 定位的感測器之間的 yaw 偏移，是能通過每一項分數檢查的安裝校正誤差。轉彎會被排除，因為有限弦長在曲線中會落後瞬時航向，製造出偏差。在 COSS 錄製檔上，僅用直線路段讓估計值從混淆的 -11.5 度變成乾淨的 -12.66 度。

### `ndt_benchmark_report.py` 與 `export_ndt_frames.py`

即時重播無法公平比較兩個匹配器：較慢的那個趕不上掃描預算而丟掃描，每丟一次先驗就更舊、分數更差、無法通過門檻，量到的是崩潰而非速度比。`export_ndt_frames.py` 把系統實際使用的（掃描、初始猜測）對連同地圖寫進一個平面檔；離線把同一序列餵給每一方，讓「同樣的工作」成為結構上的保證。

```bash
python3 scripts/testing/localization/export_ndt_frames.py --run tmp/demo-runs/<run> --out tmp/ndt-frames.bin
python3 scripts/testing/localization/ndt_benchmark_report.py gpu=<dir> cpu=<dir>
```

`ndt_benchmark_report.py` 回報速度、成本與**等價性**（迭代次數與分數）：若兩者沒有收斂到同一處，速度就沒有意義。

### Jetson 效能分析

```bash
python3 scripts/testing/localization/tegrastats_summary.py <run_dir>/tegrastats.log --skip-seconds 60
```

`play_launch` 的每節點 GPU 使用率與功率在 Jetson 上是 `nan`，因為 Tegra 沒有 NVML；`tegrastats` 是唯一來源。在 Orin 上功率很重要：把 NDT 移到 GPU 是在固定功率範圍內釋出 CPU，只有電軌數據能證實。`--skip-seconds` 把地圖載入與 TensorRT 暖機排除在穩態之外。

### 地圖檢查

```bash
python3 scripts/testing/localization/mapcheck/map_coverage.py --run <run_dir>
python3 scripts/testing/localization/mapcheck/map_agreement.py --run <run_dir>
```

`map_coverage.py` 在放寬量測範圍 crop box 之前先問：地圖有延伸那麼遠嗎？已建圖區域之外的點無法約束姿態，而且降採樣濾波器保留固定點數，未建圖的遠距回波會*稀釋*提供約束的點。它很便宜：在 2 m 網格上做覆蓋測試，不做最近鄰搜尋。

`map_agreement.py` 以多個觀測姿態上的最近鄰比對接著回答：

- **地面還是植被？** 地面在建圖與錄製之間不會移動，所以位移的地面回波代表地圖在那裡有誤；樹葉隨風與季節移動，在每個距離都不一致。
- **地圖變形還是樹葉晃動？** 多個車輛姿態看到同一個地圖網格以同樣方式位移，代表地圖位移了，例如建圖時的 SLAM 漂移；每個觀測者看到的都不同則是雜訊。

## 依症狀選擇腳本

| 症狀 | 從這個開始 |
|---|---|
| `/localization/pose_estimator/pose_with_covariance` 上完全沒有姿態 | `check_ndt_activated.py` |
| 姿態存在，但點雲相對地圖在滑動 | `ndt_alignment_report.py` |
| 車輛停著時姿態在抖 | `ndt_quality_report.py` |
| 本來追得好，中途發散 | `ndt_timeseries.py` |
| `initial_to_result_distance` 行進時大、停車時小 | `check_imu_velocity.py` |
| 直路上航向偏掉一個常數 | `ndt_yaw_bias.py` |
| 離開地圖中心後定位變差 | `mapcheck/map_coverage.py`，接著 `map_agreement.py` |
| 這裡可以、上車就不行 | `tegrastats_summary.py`，接著 `ndt_benchmark_report.py` |
| 你什麼都沒改，連續多次執行卻不一致 | `capture_initial_pose.py` / `set_initial_pose.py` |

## 相關頁面

- [NDT 調校](./ndt-tuning.md)：拿到答案之後要做什麼
- [定位方法](./localization-methods.md)：`ndt`、`cuda_ndt`、`mcl`
- [地圖](./maps.md)：在怪罪匹配器之前先驗證地圖
- [執行時檢視](../concepts/inspecting.md)：這些工具底下的通用 `ros2` 工具
- 腳本自己的參考文件：
  [`scripts/testing/localization/README.md`]([[ autosdv_src ]]/scripts/testing/localization/README.md)
