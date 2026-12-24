<!--
Translation Metadata:
- Source file: 03-logging-simulation.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 3. 記錄重播模擬

與上一頁相同的堆疊，但把感測、定位與感知放了回去，並由一段真實行駛的錄製供應。**車輛不再被告知自己在哪裡**：它每秒十次靠把 LiDAR 回波與地圖匹配來推算，而這個估計可能變慢、出錯或完全失去。這就是[第 1 章](./01-first-run.md)替你執行的東西。

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/logging_sim_video/logging-sim.webm" type="video/webm">
  </video>
  <figcaption>兩個終端機，然後是關鍵的一刻：堆疊啟動、錄製開始、在 RViz 點下一個姿態，散開的即時掃描就貼合到地圖上，並在車輛行駛期間一直貼著。</figcaption>
</figure>

## 前置條件

地圖 [`data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) 已納入版本控制。2.8 GB 的錄製檔則沒有：

```bash
just coss download-rosbag    # 只需一次
```

它以 `synology-dl` 從 NEWSLab 的 Synology Drive 下載 1.6 GiB 的 zip（以 `cargo install` 安裝，所以必須先有 [Rust](https://rustup.rs/)），解開成 `data/rosbags/outdoor_20251226_153115`，並驗證其 SHA-256。過程中需要約 4.4 GiB 的空間。重跑只會檢查 checksum，所以下載中斷後重跑是安全的。`just demo run` 也會取得它，所以你可能已經有了。

!!! tip "準備多台機器"

    多台機器同時從一台檔案伺服器拉 1.6 GiB 會很慢。事先把解開後的 `data/rosbags/outdoor_20251226_153115` 目錄複製到每台機器；checksum 檢查會讓 `just coss download-rosbag` 不做任何事。

## 啟動

兩個終端機都需要[環境](../concepts/environment.md)。

**終端機 1，堆疊：**

```bash
source install/setup.bash

play_launch launch autosdv_launch logging_simulator.launch.yaml \
  pose_source:=ndt \
  launch_perception:=false
```

注意 `.yaml`：旁邊的 `logging_simulator.launch.xml` 是 Autoware 的版本，不認得 AutoSDV 的感測器。開始播放錄製前，先等數十秒讓 490 萬點的地圖載入；在那之前掃描匹配器什麼都做不了。

**終端機 2，資料：**

```bash
source install/setup.bash

ros2 bag play data/rosbags/outdoor_20251226_153115 --clock
```

!!! danger "`--clock` 不是選用的"

    堆疊跑在取自 `/clock` 主題的模擬時間上。沒有 `--clock` 就沒有東西發佈它，時鐘永遠不會前進，系統什麼都不做，也沒有任何錯誤。這是本頁最常見的失敗。如果什麼都沒發生，先檢查：

    ```bash
    ros2 topic echo /clock --once
    ```

??? note "`just` 捷徑"

    ```bash
    just coss logging-sim      # 終端機 1，預設走 CPU 路徑
    just coss play-rosbag      # 終端機 2
    just coss logging-sim gpu  # 有 GPU 的話，用 cuda_ndt 與感知
    ```

## 無支援 GPU 時的執行方式

預設值需要 GPU：`pose_source:=cuda_ndt` 使用 CUDA，而感知會載入 TensorRT 模型。上面啟動指令中的兩個參數移除了這兩個需求：

- `pose_source:=ndt` 選用 Autoware 以 OpenMP 實作的 **CPU** 掃描匹配器：每個掃描較慢，但正確。在桌上型 CPU 上它維持了完整的 10 Hz，行駛階段 p95 為 44 毫秒，預算是 100 毫秒。如果姿態落後車輛，就是機器的預算用盡了。
- `launch_perception:=false` 發佈空的物件清單，而不載入模型。定位並不依賴感知。

!!! warning "顯卡比 CUDA toolkit 新，結果和沒有 GPU 一樣"

    `cuda_ndt` 在執行期才編譯 kernel，所以 toolkit 必須認得該 GPU 的架構。不認得時，匹配器在第一個掃描就掛掉：

    ```
    thread 'main' panicked at cubecl-cuda-0.8.1/src/compute/context.rs:161:17:
    [Compilation Error]
        nvrtc: error: invalid value for --gpu-architecture (-arch)
    ```

    launcher 仍回報每個節點就緒，但下游什麼都沒有發佈，連 EKF 也沒有。重新編譯救不了；把工作空間指向對該顯卡夠新的 toolkit（RTX 5090，sm_120，需要 CUDA 12.8）：

    ```bash
    just demo check                                  # 會說它們合不合
    CUDA_HOME=/usr/local/cuda-12.8 direnv reload     # 或用 update-alternatives
    ```

    `.envrc` 會依序解析 `CUDA_HOME`、`CUDA_PATH`、`/usr/local/cuda`，並把該 toolkit 的 `lib64` 放進 `LD_LIBRARY_PATH`。沒有夠新的 toolkit 時，請用 `pose_source:=ndt`。車輛的 Jetson Orin 不受影響。

## 初始姿態

NDT 精修一個估計值，而不是搜尋整張地圖，所以需要一個起點。

- **在 RViz 中**：用 `2D Pose Estimate`，點在錄製起始位置附近。
- **自動**：`just coss demo` 會在重播開始 8 秒時發佈一個已知姿態，讓結果可重現。

**要在 bag 播放中設定。** 初始化器會跑一次 NDT 對齊，需要即時掃描與正在前進的時鐘；在重播開始前點，什麼都不會發生。

!!! tip "錄製從哪裡開始"

    | | x | y | 朝向 |
    |---|---|---|---|
    | 行駛起點 | −1.84 | −8.28 | 約 175° |

    單位是 `map` 座標系的公尺。點在兩公尺內就夠了；**朝向**最重要，因為朝反方向的姿態不會收斂。

錄製本身的 GNSS *不會*被使用（`use_gnss:=false`）：它是單點定位、約有 20 公尺的散佈，而且與行進方向不一致，會讓車輛每次被初始化在不同地方。

## 重播監看

!!! warning "車輛在前 116 秒是停著的"

    第一次超過 0.2 m/s 的移動在 **+116.3 秒**；接著行駛 41 秒，最高 1.58 m/s。

**在 RViz 中**，看即時點雲與地圖的關係。定位正常時，點雲*貼在*地圖上，牆對齊牆；失敗時，點雲會滑動或以固定偏移停在旁邊。這比任何節點自己回報的狀態都可靠。

**在第三個終端機中**：

```bash
ros2 topic hz /localization/pose_estimator/pose_with_covariance
```

預期約 10 Hz，每個 LiDAR 掃描一個姿態；明顯偏低表示匹配器跟不上。以下腳本檢查的是定位正常運作，而不只是節點在跑：

```bash
python3 scripts/testing/localization/check_ndt_activated.py
python3 scripts/testing/localization/ndt_quality_report.py
python3 scripts/testing/localization/ndt_alignment_report.py
```

## 讀懂結果

`just demo run` 與這些腳本印出的量測數據：

| 指標 | 意義 | 健康的樣子 |
|---|---|---|
| **NVTL** | 掃描與地圖匹配得多好 | 穩定，沒有崩落 |
| **TP** | 另一個匹配分數 | 穩定 |
| **`exe_ms`** | 一次掃描匹配的時間 | p95 遠低於 100 毫秒 |
| **iterations** | 每次匹配的最佳化步數 | 個位數低值 |
| **publish gap** | 兩次姿態之間的時間 | 約 0.100 秒 |

!!! warning "迭代次數卡在上限，代表根本沒有姿態"

    碰到 `max_iterations` 的那一幀會被當成**未收斂**而丟掉，所以沒有發佈姿態：

    ```
    The number of iterations has reached its upper limit.
    The number of iterations: 30, Limit: 30.
    ```

    整套系統看起來仍然「定位正常」，因為 EKF 持續以輪速里程計與 IMU 發佈 `/localization/kinematic_state`。線索是：`/localization/pose_estimator/pose_with_covariance` 是 0 則訊息，而 `/localization/kinematic_state` 有好幾千則。

`track`（移動中）的匹配成本約是 `init`（停著）的兩倍，所以處於邊緣的機器會在車輛移動時失敗，而不是在啟動時。

## 疑難排解

**播放 bag 時什麼都沒發生。** `--clock`；見上文。

**姿態始終沒出現，或跳到原點。** 沒有初始姿態，或離真實位置太遠而無法收斂。請重新設定，並靠近一些。

**點雲在中途漂離地圖。** 匹配失去了；NVTL 會在漂移可見之前就崩落。

**主題存在但沒有人訂閱。** 比對兩端的 QoS：

```bash
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
```

`RELIABLE` 的訂閱者不會從 `BEST_EFFORT` 的發佈者收到東西。參閱[執行時檢視](../concepts/inspecting.md)。

**感知要花好幾分鐘啟動。** TensorRT 正在編譯引擎。執行一次 `just setup-autoware-data`，接著 `just build-engines`；少了前者，引擎會在*每一次*啟動時重建。

## 定位方法比較

重播每次都餵入相同的輸入，所以是比較方法的地方：

```bash
play_launch launch autosdv_launch logging_simulator.launch.yaml pose_source:=cuda_ndt
play_launch launch autosdv_launch logging_simulator.launch.yaml pose_source:=ndt
play_launch launch autosdv_launch logging_simulator.launch.yaml pose_source:=mcl
```

`mcl` 需要佔據網格與 2D `LaserScan`。參閱[定位方法](../guides/localization-methods.md)。

## 摘要

| | 路徑規劃模擬 | 記錄重播模擬 |
|---|---|---|
| 姿態 | 給定 | **估測，而且可能失敗** |
| 物件 | 你放置的 | 由真實回波偵測 |
| 感測器資料 | 沒有 | 一段真實錄製 |
| 最難的部分 | 挑一個好目標 | 維持定位 |

**接下來：** [4. 啟動層次](./04-behind-the-recipe.md)，看 `just demo run` 一直以來在做什麼。
