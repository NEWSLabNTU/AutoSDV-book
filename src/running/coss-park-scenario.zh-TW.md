<!--
Translation Metadata:
- Source file: coss-park-scenario.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# COSS 公園場景

以一道指令，讓定位堆疊對著錄製的行駛資料重播，並在最後產生指標報告。它不需要車輛。錄製資料是 [COSS Park 測試 bag](datasets.md#coss-park-測試-bag)；地圖是儲存庫中的 [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning)。

若要親手執行同樣的重播，並了解它呈現什麼，請依照[記錄重播模擬](../tutorial/03-logging-simulation.md)進行。

## 用法

```bash
just demo check        # 先決條件是否齊備？
just demo run          # 全部
just demo stop         # 停止它留下來繼續執行的堆疊
```

`just demo run` 會依序做以下事情：

1. 如果 rosbag 不存在，就取得它
2. 停止先前執行所留下的任何記錄重播模擬
3. 以 `pose_source:=cuda_ndt`、`use_gnss:=false` 啟動 `logging_simulator.launch.yaml`，並在 `$DISPLAY` 已設定時啟動 RViz
4. 等待匹配器載入 490 萬點的地圖，最多 240 s
5. 啟動輪速縮放器（係數 0.5），並把 bag 的速度主題重新對應，使其經過它
6. 把定位、車輛狀態、診斷與 TF 主題錄製到 `tmp/demo-runs/<label>_<stamp>/bag`
7. 重播 bag，並在播放到 8 s 時發佈初始姿態
8. 印出指標，並 **讓堆疊繼續執行** 以供檢視

!!! warning "`just demo run` 與 `just demo stop` 停止的不只是這個示範"

    兩者都會殺掉機器上的每一個 `component_container` 與 `rviz2` 行程，而不只是屬於這個示範的那些。不要在另一個 ROS 2 系統旁邊執行它們。

## 變體

| Recipe | 差異 |
|---|---|
| `just demo run-headless` | 沒有 RViz，且最後會停止堆疊 |
| `just demo run-manual-init` | 沒有初始姿態：由你自己在 RViz 中設定 |
| `just demo run-raw-speed` | 使用錄製的輪速而不經過縮放器：姿態會突然跳動 |

每一個都接受一個選用的標籤，作為其執行目錄的名稱。以下環境變數會改變 `just demo run`：

| 變數 | 預設值 | 意義 |
|---|---|---|
| `POSE_SOURCE` | `cuda_ndt` | `ndt` 會執行 Autoware 的 CPU 匹配器 |
| `NDT_USE_GPU` | `1` | `0` 會執行 `cuda_ndt` 自己的 CPU 路徑 |
| `RATE` | `1.0` | 播放速率 |
| `KEEP_UP` | `true` | `false` 會在最後停止堆疊 |

## 結果

```bash
just demo report                      # 最近一次執行的指標
just demo report <run_dir>            # 指定某次執行
just demo list-runs
just demo compare a=<dir> b=<dir>     # 並排比較多次執行
just demo map-quality                 # 地圖是否涵蓋掃描，並與它吻合？
just demo yaw-bias                    # 車頭朝向與行進方向的比較
just demo clean                       # 刪除各次執行（每次數 GB）
```

輸入是固定的錄製資料，所以對更動前後的兩次執行使用 `compare`，就能看出該更動的影響。每項指標的意義說明在[記錄重播模擬](../tutorial/03-logging-simulation.md#讀懂結果)中。

## 匹配器基準測試

```bash
just demo bench                 # GPU 上的 cuda_ndt、同一份程式碼在 CPU 上，以及 Autoware 的
just demo bench-offline         # 以完全相同的錄製輸入比較 GPU 與 CPU
just demo bench-nvtl-probe      # 在相同姿態下，兩者的 NVTL 評分是否一致
just demo bench-report <tsv>    # 由已錄製的執行重新產生報告
```

比較速度時請使用 `bench-offline`：兩邊得到完全相同的輸入，而即時執行看到的掃描則各不相同。

## 相關頁面

- [資料集與 Rosbag](./datasets.md)
- [定位診斷](../guides/localization-diagnostics.md)
- [指令參考](../reference/commands.md#demo端到端執行的場景)
