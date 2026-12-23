<!--
Translation Metadata:
- Source file: localization-diagnostics.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 定位診斷

`ros2 topic hz` 只說明主題正在發佈，而不說明上面的姿態是對的；定位典型的失敗，正是一套自信地發佈錯誤姿態的系統。[`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization) 中的腳本回答 `ros2` 無法回答的問題。本頁說明每個腳本回答哪個問題；拿到答案後要做什麼，見 [NDT 調校](./ndt-tuning.md)，各腳本的選項見其 [README]([[ autosdv_src ]]/scripts/testing/localization/README.md)。

## 使用方式

每個腳本都需要 ROS 環境與工作空間在路徑上：

```bash
source scripts/env.sh
python3 scripts/testing/localization/check_ndt_activated.py
```

即時工具訂閱執行中的系統：先啟動系統，再在另一個終端機執行。離線工具讀取已記錄的執行目錄，不需要任何東西在跑。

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

```bash
python3 scripts/testing/localization/check_ndt_activated.py --timeout 20
python3 scripts/testing/localization/ndt_quality_report.py --seconds 120 --label res2.0
python3 scripts/testing/localization/ndt_alignment_report.py --seconds 60
python3 scripts/testing/localization/ndt_timeseries.py --seconds 300 -o tmp/ndt
python3 scripts/testing/localization/check_imu_velocity.py --seconds 200
./scripts/testing/localization/launch_monitors.sh
```

- **`check_ndt_activated.py`** 在匹配器已啟用時離開碼為 0，否則為 1，並在可能時印出原因。初始化還需要一份被接受的掃描：它必須能轉換到 `base_link`，且最遠點達到 `sensor_points.required_distance`（10 m），所以短距的掃描會靜默地餓死初始化。
- **`ndt_quality_report.py`** 刻意省略 NVTL，因為 NVTL 偏好會讓姿態變差的設定；見 [NDT 調校](./ndt-tuning.md#nvtl-作為收斂門檻)。
- **`ndt_alignment_report.py`** 以發佈的姿態量測每個掃描點到最近地圖點的距離，停車與行進的影格分開回報。不同於 NVTL，它不是由受質疑的估計器產生的。
- **`ndt_timeseries.py`** 以模擬時鐘寫出 `tmp/ndt.csv` 與 `tmp/ndt.png`。`iteration_num` 卡在上限是最早的警訊；`skipping_publish_num` 超過上限代表 NDT 已停用，EKF 正在推算。
- **`check_imu_velocity.py`** 檢查 IMU 的軸向（停車時，水平的 IMU 回報 az ≈ +9.81）、每個訊號相對於收斂中 NDT 姿態的尺度（0.90 代表車輛比輪子說的多移動 11 %），以及頻率與缺口。
- 在把 GNSS 當作參照*之前*先確立其品質：沒有 RTK 時，它只是粗略的初始化種子。

## 自動姿態種子

手動放置的初始姿態會讓每次執行的起點略有不同，看起來像參數差異。擷取一次姿態再重放：

```bash
# 一次就好：在 RViz 中放置姿態，等 NDT 穩定，然後擷取它
python3 scripts/testing/localization/capture_initial_pose.py COSS

# 之後每次執行
python3 scripts/testing/localization/set_initial_pose.py COSS
```

姿態寫入 `data/initial_poses/<name>.yaml`，取自 NDT 收斂之後的 `/localization/kinematic_state`。`set_initial_pose.py` 與 RViz 的 2D Pose Estimate 一樣呼叫 `/localization/initialize`，方法為 AUTO，所以 NDT 仍會對著地圖精修姿態。直接發佈 `/initialpose3d` **不會**初始化 Autoware。

## 離線執行分析

```bash
scripts/testing/localization/run-ndt-replay.sh <label>
POSE_SOURCE=ndt scripts/testing/localization/run-ndt-replay.sh builtin
```

這會重播 COSS 錄製檔（前 115.7 s 停著，接著行駛 41.3 s），並把所有 NDT 診斷主題、啟動輸出、`/diagnostics`、GNSS 與 EKF 狀態記錄到 `tmp/ndt-replay/<label>_<timestamp>/`。`just demo run` 做同樣的事，另含資料下載、姿態種子與指標報告；見 [COSS 公園場景](../running/coss-park-scenario.md)。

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

- **離線比較兩個匹配器**，使用匯出的影格：在即時重播中，較慢的那個會丟掃描、先驗變舊，量到的是崩潰而非速度比。

    ```bash
    python3 scripts/testing/localization/export_ndt_frames.py --run tmp/demo-runs/<run> --out tmp/ndt-frames.bin
    python3 scripts/testing/localization/ndt_benchmark_report.py gpu=<dir> cpu=<dir>
    ```

- **在 Jetson 上使用 `tegrastats_summary.py`**：`play_launch` 的每節點 GPU 數據在那裡是 `nan`，因為 Tegra 沒有 NVML。`--skip-seconds 60` 把地圖載入與 TensorRT 暖機排除在外。
- **放寬 crop box 之前，先執行 `map_coverage.py`**：已建圖區域之外的回波會稀釋提供約束的點。接著用 `map_agreement.py` 分辨地圖錯誤（多個姿態看到同一個網格以同樣方式位移）與樹葉（隨機地不一致）。

## 相關頁面

- [NDT 調校](./ndt-tuning.md)：拿到答案之後要做什麼
- [地圖](./maps.md)：在怪罪匹配器之前先驗證地圖
- [執行時檢視](../concepts/inspecting.md)：這些工具底下的通用 `ros2` 工具
