<!--
Translation Metadata:
- Source file: container.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 桌面容器

一個 Docker 映像檔，內含 ROS 2、Autoware 與 AutoSDV 的必要相依項，以及一個能在瀏覽器中開啟、附有 RViz 的桌面。它可在 Windows、Linux 與 macOS（Intel 與 Apple Silicon）上執行。它不是那個已停止維護的 [`docker/` 映像檔](../getting-started/installation/docker.md)。

## 映像檔

| 映像檔 | 內容 |
|---|---|
| `jerry73204/autosdv:desktop` *（啟動腳本的預設值）* | 所有必要相依項，**不含 AutoSDV 的建置結果**。你的 checkout 會掛載在 `/workspace`，由你在那裡建置 |
| `jerry73204/autosdv:sim` | 與上者相同，另外在 `/opt/AutoSDV` 有一個已建置好的工作空間：不必建置就能執行模擬。內容凍結於 2026 年 9 月 |

`:desktop` 是多架構的 tag：Docker 在 Windows、Linux 與 Intel Mac 上會拉取 amd64 映像檔，在 Apple Silicon 上則拉取 arm64 映像檔。

## 需求

| | |
|---|---|
| **Docker Desktop**（Linux 上可用 Docker Engine） | [docs.docker.com/desktop](https://docs.docker.com/desktop/) |
| **磁碟** | 30 GB 可用空間 |
| **配給 Docker 的記憶體** | 最低 8 GB，**建議 12 GB**；參閱 [Docker 記憶體](#docker-記憶體) |
| **下載量** | Apple Silicon 為 5.4 GB，其他平台為 14.3 GB（以 `:sim` 量測） |

不需要 GPU。在 macOS 上則不可能有 GPU：hypervisor 不會把 GPU 提供給容器。

## 容器啟動

地圖在儲存庫中，不在映像檔中，所以先 clone 儲存庫，再執行啟動腳本：

=== "Linux / macOS"

    ```bash
    git clone https://github.com/NEWSLabNTU/AutoSDV.git
    cd AutoSDV
    ./docker/desktop/autosdv.sh                                       # :desktop
    ./docker/desktop/autosdv.sh --image jerry73204/autosdv:sim        # 或 :sim
    ```

=== "Windows (PowerShell)"

    ```powershell
    git clone https://github.com/NEWSLabNTU/AutoSDV.git
    cd AutoSDV
    .\docker\desktop\autosdv.ps1                                      # :desktop
    .\docker\desktop\autosdv.ps1 -Image jerry73204/autosdv:sim        # 或 :sim
    ```

    如果 PowerShell 回應 *"running scripts is disabled"*，請為你的帳號允許本機腳本，只需一次：

    ```powershell
    Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
    ```

第一次執行會拉取映像檔、啟動容器，並在其中開啟一個已載入 ROS 2 與 Autoware 環境的 shell。桌面位於：

```
http://localhost:6080/vnc.html?autoconnect=1&resize=remote
```

再次執行啟動腳本，就會得到 **同一個容器中的第二個 shell**；記錄重播模擬需要兩個。shell 關閉後，容器仍會繼續執行。

### 掛載

| 容器中 | 主機上 | 使用者 |
|---|---|---|
| `/workspace` | 儲存庫，或 `--workspace DIR` | 你的工作。這是唯一在移除容器後內容仍會保留的地方 |
| `/opt/AutoSDV/data` | 儲存庫的 `data/` | `:sim`，用於它的地圖與 rosbag |

掛載、映像檔與 GPU 存取在容器建立時就固定了。若要更改其中任何一項，請停止容器再重新啟動。

### 啟動腳本選項

| | Linux / macOS | Windows | 環境變數 |
|---|---|---|---|
| 使用另一個映像檔 | `--image IMAGE` | `-Image IMAGE` | `AUTOSDV_IMAGE` |
| 在 `/workspace` 掛載另一個目錄 | `--workspace DIR` | `-Workspace DIR` | `AUTOSDV_WORKSPACE` |
| 先取得較新的映像檔 | `--pull` | `-Pull` | |
| 把 NVIDIA GPU 傳入容器 | `--gpu` | `-Gpu` | |
| 停止並移除容器 | `--stop` | `-Stop` | |
| 使用 6080 以外的瀏覽器連接埠 | | | `AUTOSDV_PORT` |
| 使用 `autosdv` 以外的容器名稱 | | | `AUTOSDV_CONTAINER` |

`--gpu` 在 Linux 上需要 NVIDIA Container Toolkit，以及至少 570.124.06 版的 NVIDIA 驅動程式。在 Windows 上，它透過 Docker Desktop 的 WSL2 GPU 支援運作。

## 模擬

在 `:desktop` 中，先在 `/workspace` 建置你的 checkout 一次：

```bash
just build
```

接著，在任一個映像檔中，執行[第一次執行](../tutorial/01-first-run.md)中的模擬。載入地圖時，RViz 會有大約 90 秒是黑的。

當你自己呼叫 `play_launch` 時，請加上 `--container-mode observable`。預設值（`isolated`）會為每個可組合節點啟動一個行程，可能耗盡 Docker 的記憶體。以記錄重播模擬量測：

| `--container-mode` | 行程數 | 記憶體 |
|---|---|---|
| `isolated`（預設） | 126 | 4.56 GiB |
| `observable` | 49 | 2.05 GiB |

這些模式的說明在 [play_launch](../tutorial/06-play-launch.md#容器模式) 中。

## Docker 記憶體

在 **Docker Desktop 的 Settings、Resources、Memory** 中設定：機器有餘裕時設為 12 GB，至少 8 GB。Linux 上的 Docker Engine 沒有這種限制。

記憶體太少時，互不相干的節點會在啟動時當掉，而且沒有任何訊息提到記憶體：

```
Composable node '/map/lanelet2_map_visualization' crashed: killed by signal 6 (Aborted)
Composable node '/adapi/node/vehicle_metrics' crashed: killed by signal 6 (Aborted)
```

在尋找錯誤之前，請先提高記憶體並使用 `--container-mode observable`。

## 離線散佈

若要安裝在許多機器上，請匯出映像檔一次，再於區域網路上提供：

```bash
OUT_DIR=/srv/autosdv ./docker/desktop/export-images.sh          # 兩種架構
./docker/desktop/serve-images.sh /srv/autosdv                   # 印出位址
```

`AUTOSDV_IMAGE` 或 `AUTOSDV_VARIANT` 可選擇另一個映像檔。匯出內容還包含 COSS Park 的錄製（`ROSBAG=0` 會略過它）與一份 `READ-ME-FIRST.txt`。每位使用者下載適合自己機器的檔案並載入；之後啟動腳本就不會拉取任何東西：

| 機器 | 檔案 |
|---|---|
| Windows、Linux、Intel Mac | `AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz` |
| Apple Silicon Mac | `AutoSDV-for-Apple-Silicon-Mac.tar.gz` |

```bash
docker load -i AutoSDV-for-Apple-Silicon-Mac.tar.gz
```

## 限制

- **車輛。** 在車上執行 AutoSDV 時，請使用[原生安裝](../getting-started/installation/overview.md)。
- **`pose_source:=cuda_ndt`** 需要 NVIDIA GPU。沒有的話，請使用 `pose_source:=ndt`。
- **感知** 需要 GPU 與 TensorRT 引擎，而映像檔不含這些引擎。請使用 `launch_perception:=false`。
- **缺少地圖會讓地圖載入器當掉。** 當 `map_path` 中沒有地圖時，`lanelet2_map_loader` 會以 `killed by signal 11` 結束；在 `:sim` 中，請檢查 `data` 掛載。
