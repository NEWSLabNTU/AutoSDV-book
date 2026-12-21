<!--
Translation Metadata:
- Source file: 12-localize-on-the-map.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 12. NDT 定位

車子能在[第 11 章](11-build-the-map.md)的地圖上定位嗎？不必開車就能知道：透過堆疊重播建圖用的 bag，讓 NDT 把每一次掃描與由它建立的地圖匹配，然後閱讀一份說明定位維持得多好的報告。

| | |
|---|---|
| **你將會** | 透過 Autoware 的定位重播建圖 bag、看著掃描貼合牆壁移動，並閱讀定位報告 |
| **你需要** | 第 11 章的地圖資料夾與建圖 bag；任何一台有 NVIDIA GPU 的 AutoSDV 機器（不需要車） |
| **時間** | 不到一小時 |
| **先備內容** | [第 11 章](11-build-the-map.md)、[記錄重播模擬](03-logging-simulation.md)、[NDT 調校](../guides/ndt-tuning.md)、[定位診斷](../guides/localization-diagnostics.md) |

請從 AutoSDV 複本的根目錄、在 `direnv` 已載入的終端機中執行指令，如第 11 章的[指令與資料夾](11-build-the-map.md#指令與資料夾)所述。

## 步驟 1：Bag 重播

這就是用你自己的資料進行的[記錄重播模擬](03-logging-simulation.md)：堆疊依照 bag 的時鐘執行，沒有感測器驅動程式，也沒有車輛介面。一道指令就完成整次執行：

```bash
just map replay car_b $HOME/maps/corridor rosbags/map_20261120_101500
```

請寫出錄製這份 bag 的那台車。接著這個 recipe 會：

1. 以室內定位設定在你的地圖上啟動堆疊；終端機有顯示器時也會啟動 RViz；
2. 等待地圖載入，大約需要半分鐘；
3. 把定位輸出錄製在 bag 旁邊；
4. 播放 bag 中原始的 LiDAR、IMU 與輪速，並在 bag 中的車子仍停在起始標記上時設定初始姿態；
5. 在 bag 結束時停止一切，並印出報告。

這些就是[第 13 章](13-ndt-lap.md#室內啟動設定)行駛時所用的設定：Autoware 內建的 NDT 與 `indoor` 預設組態。

!!! tip "背後的指令"
    `DRY_RUN=1 just map replay ...` 會印出啟動、錄製、播放與報告的指令，而不執行它們。

## 步驟 2：初始姿態

NDT 需要一個車子位置的初步猜測。這個 recipe 給它的是地圖原點，朝向 +x。對你的建圖 bag 來說位置是正確的，因為 GLIM 地圖的原點就是錄製開始的地方。**請檢查朝向**：第 11 章[迴路檢查](11-build-the-map.md#迴路檢查)的 *起始方向* hint 會說明車子當時朝向哪一邊。如果不是 +x，或 bag 是從別處開始的，請自行給出姿態：在地圖座標系中，以公尺為單位的 x 與 y，以及以弧度為單位的朝向。

```bash
SEED_POSE="0 0 3.14" just map replay car_b $HOME/maps/corridor BAG       # 朝向 -x
SEED_POSE="1.0 -0.5 0" just map replay car_b $HOME/maps/corridor BAG     # 從別處開始
```

使用 `SEED_POSE=none` 時，這個 recipe 會把姿態留給你設定。請在 bag 中的車子靜止時，於 RViz 中使用 *2D Pose Estimate*：在輪速維持為零達 3 s 之前，Autoware 會拒絕初始姿態。`RATE=0.5` 會以半速播放 bag，讓你的時間加倍。

## 步驟 3：NDT 分數

看著掃描貼合到地圖的牆上，並跟著行駛移動。NDT 的分數 NVTL 會隨著掃描更加吻合而上升。在第二個終端機中執行：

```bash
ros2 topic echo /localization/pose_estimator/nearest_voxel_transformation_likelihood
```

## 步驟 4：定位報告

bag 結束時會出現報告：

```text
Localization: .../rosbags/map_20261120_101500_replay_20261121_143000
  duration_s         <seconds over which NDT published>
  localized_share    <share of 0.5 s bins with NVTL >= 2.0, from 0 to 1>
  nvtl_median        <median NVTL>
  nvtl_min           <lowest NVTL>
  nvtl_gate          2.0
  scan_to_map        {'scans': <n>, 'median_m': <m>, 'p90_m': <m>, 'points_on_map': <0 to 1>}
  report: .../rosbags/map_20261120_101500_replay_20261121_143000/localization.yaml
```

| 量測值 | 說明 |
|---|---|
| `localized_share` | 以 0.5 s 為一格，NDT 分數至少達到門檻（NVTL ≥ 2.0）的比例。沒有 NDT 輸出的格子算作未定位。預期值接近 1 |
| `nvtl_median`、`nvtl_min` | 整趟行駛中 NDT 的分數。中位數應該明顯高於門檻；短暫下降是正常的。NVTL 取決於 NDT 的體素大小，所以只能比較設定相同的執行 |
| `scan_to_map` | 每 0.5 s 取一次掃描，放在估計的姿態上；`median_m` 與 `p90_m` 是掃描點到最近地圖點的距離，`points_on_map` 是掃描中落在地圖上的點所占的比例 |

比例偏低或距離偏大，問題可能在地圖（牆壁重影或模糊拖曳、體素太粗）、初始姿態，或某段可供匹配的特徵很少的走廊：一面又長又沒有特徵的牆，在沿著牆的方向上約束很弱。

`just map replay` 這個流程已經用一份室內繞圈 bag 測試過，從啟動到報告都無人操作。

!!! tip "兩組設定的比較"
    bag 後面的參數會傳給啟動檔，並優先於 recipe 自己的參數，所以一份 bag 就能評比兩種設定。`just map replay car_b $HOME/maps/corridor BAG pose_source:=cuda_ndt` 會改用 CUDA 匹配器。每次執行都會寫出自己的報告。

## 成果

重播錄製資料中有一份 `localization.yaml`，說明車子在你的地圖上定位得多好；你也親眼看過堆疊在繞行迴路時維持住姿態。接下來，[第 13 章](13-ndt-lap.md)會在車道迴路上規劃路線並行駛。

## 疑難排解

| 症狀 | 可能原因或處理方式 |
|---|---|
| *no metadata.yaml* | 錄製沒有正常關閉；這個資料夾不是完整的 bag |
| *BAG has no /sensing/lidar/...* | bag 來自使用另一種 LiDAR 的車；請寫出錄製它的那台車 |
| *the stack exited* | 閱讀訊息中所指的 `tmp/map-replay-launch.log` |
| 報告顯示：*the bag has no ... nearest_voxel_transformation_likelihood* | NDT 從未執行：初始姿態被拒絕，或從未設定。請看 `tmp/map-replay-seed.log` |
| 從第一秒起掃描就落在牆的旁邊 | 車子不是從地圖原點、朝向 +x 開始的；請傳入 `SEED_POSE` |
| 工作站上沒有任何節點啟動；DDS 緩衝區錯誤 | 工作空間的 CycloneDDS 設定檔要求 10 MB 的 socket 緩衝區：`sudo sysctl -w net.core.rmem_max=10485760` |
| 找不到套件，或節點在執行但每個主題都是空的 | 終端機不在複本的根目錄、`.envrc` 尚未允許（`direnv allow`），或複本尚未建置 |
