<!--
Translation Metadata:
- Source file: coss-park-scenario.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# COSS 公園場景

以一道指令讓定位堆疊對著錄製的行駛資料重播，產生指標報告，不需要車輛。錄製資料是 [COSS Park 測試 bag](datasets.md#coss-park-測試-bag)；地圖是 [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning)。若要親手重播，請依照[記錄重播模擬](../tutorial/03-logging-simulation.md)。

## 用法

```bash
just demo check        # 先決條件是否齊備？
just demo run          # 全部
just demo stop         # 停止它留下來繼續執行的堆疊
```

`just demo run` 在 rosbag 不存在時取得它，以 `pose_source:=cuda_ndt` 與 `use_gnss:=false` 啟動 `logging_simulator.launch.yaml`，等待地圖載入，把錄製的輪速乘上 0.5，然後重播 bag，並在播放到 8 s 時發佈初始姿態。它把定位主題錄製到 `tmp/demo-runs/<label>_<stamp>/bag`，印出指標，並 **讓堆疊繼續執行** 以供檢視。

!!! warning "`just demo run` 與 `just demo stop` 停止的不只是這個示範"

    兩者都會殺掉機器上的每一個 `component_container` 與 `rviz2` 行程。不要在另一個 ROS 2 系統旁邊執行它們。

## 變體

| Recipe | 差異 |
|---|---|
| `just demo run-headless` | 沒有 RViz，且最後會停止堆疊 |
| `just demo run-manual-init` | 沒有初始姿態：由你自己在 RViz 中設定 |
| `just demo run-raw-speed` | 使用錄製的輪速而不經過縮放器：姿態會突然跳動 |

`just demo run` 的環境變數：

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

輸入是固定的，所以對更動前後的執行使用 `compare` 就能看出其影響。指標：[記錄重播模擬](../tutorial/03-logging-simulation.md#讀懂結果)。如何解讀：[定位診斷](../guides/localization-diagnostics.md)。

## 匹配器基準測試

```bash
just demo bench                 # GPU 上的 cuda_ndt、同一份程式碼在 CPU 上，以及 Autoware 的
just demo bench-offline         # 以完全相同的錄製輸入比較 GPU 與 CPU
just demo bench-nvtl-probe      # 在相同姿態下，兩者的 NVTL 評分是否一致
just demo bench-report <tsv>    # 由已錄製的執行重新產生報告
```

比較速度請用 `bench-offline`：即時執行看到的掃描各不相同。
