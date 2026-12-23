<!--
Translation Metadata:
- Source file: requirements.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 機器需求

在自己的筆電或桌機上安裝前請先讀這一頁。兩種模擬在四核心、8 GB、沒有 GPU 的機器
上都跑得動，所以你現在用的那台大概就夠了。數字是在一台桌機上實測的：請當成下限，
而不是保證。

這一頁談的不是車上的電腦，那台 Jetson AGX Orin 的負載由感測器流量主導；見
[車輛組裝](./hardware-assembly.md)。

## 摘要

| | 最低 | 從容 |
|---|---|---|
| 作業系統 | **Ubuntu 22.04 LTS**（沒有商量餘地，見下） | Ubuntu 22.04 LTS |
| CPU | 4 核 | 8 核以上 |
| 記憶體 | 8 GB | 16 GB |
| 可用磁碟 | 20 GB | 40 GB |
| GPU | **不需要** | NVIDIA，CUDA 12.x |

最低規格能跑兩種模擬並建置工作空間；「從容」還留下跑 GPU 路徑與感知的餘裕。

### Ubuntu 22.04 需求

AutoSDV 建立在 ROS 2 Humble 上，而 Humble 沒有 24.04 的套件：不是更新的 Ubuntu、
不是 Debian，也不建議一開始就用 WSL。核心數與記憶體足夠的虛擬機可以跑模擬，但沒有
GPU。

## 磁碟

全部加起來約 **11 GB**：Autoware 4.8 GB、儲存庫約 1 GB、建置好的工作空間約 1 GB，
再加上只有記錄重播模擬才需要的 2.8 GB rosbag。

請保留 **20 GB** 可用空間，因為 rosbag 的下載檔與解開後的副本會並存一段時間，
`play_log/` 下的紀錄也會累積；自己錄 rosbag 則準備 40 GB。地圖
[`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) 就在儲存庫裡；唯一要下載的大檔是 rosbag
（[資料集與 Rosbag](../running/datasets.md)）。

## GPU

**兩種模擬都不需要 GPU。** 路徑規劃模擬完全不碰 GPU；記錄重播模擬加上
`pose_source:=ndt launch_perception:=false` 只用 CPU 也跟得上錄製速度。GPU 可以換到
兩件事：

| | 需要 | 代價 |
|---|---|---|
| `pose_source:=cuda_ndt` | CUDA，且工具鏈認得你的 GPU | 約 1 GiB VRAM |
| 感知（TensorRT 模型） | NVIDIA GPU | VRAM，外加首次啟動 **10-30 分鐘**的引擎建置 |

引擎建置每台機器、每個 Autoware 版本只需一次；`just build-engines` 讓它在第一次
啟動前完成。在那之前，請用 `launch_perception:=false`。

### 很新的 GPU

`cuda_ndt` 在執行期才編譯 kernel，所以 CUDA 工具鏈必須認得你顯示卡的架構。顯示卡
比工具鏈新時，啟動器回報每個節點都就緒，然後什麼都不發佈。Blackwell（RTX 50 系列，
sm_120）需要 **CUDA 12.8** 或更新。

```bash
scripts/check-cuda-arch.sh     # 也包含在 `just demo check` 裡
```

GPU 與選定的工具鏈不合時，它會列出已安裝且可用的工具鏈；建置前把 `CUDA_HOME` 設為
其中之一。

### RViz 所需的 OpenGL

RViz 需要真正的圖形堆疊：在只有軟體算繪的 VNC 上，它大約每秒一張畫面。請用本機
顯示器，或啟用 GPU 加速的 VNC。

## 機器檢查

```bash
just demo check
```

它會回報 rosbag、地圖、建置結果、`play_launch`、CUDA 工具鏈與你的 GPU 是否相容，
以及有沒有可用的顯示器，每個缺項都附上能解決它的頁面。這一頁背後的實測數字，包括
建置的記憶體尖峰與如何限制它，放在
[`docs/reports/host-resource-measurements.md`]([[ autosdv_src ]]/docs/reports/host-resource-measurements.md)。
