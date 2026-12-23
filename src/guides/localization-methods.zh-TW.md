<!--
Translation Metadata:
- Source file: localization-methods.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 定位方法

`pose_source` 決定 AutoSDV 如何估測自己的位置。三個選項在感測器、地圖產物與硬體上各不相同。

```bash
play_launch launch autosdv_launch autosdv.launch.yaml pose_source:=ndt
```

## 方法比較

| `pose_source` | 估測依據 | 需要的地圖產物 | 需要 GPU |
|---------------|---------|---------------|----------|
| `cuda_ndt`*（預設）* | 3D LiDAR 掃描對點雲地圖做匹配 | PCD | 是 |
| `ndt` | 同上，但在 CPU 上 | PCD | 否 |
| `mcl` | 單一 2D `LaserScan` 對佔據網格做匹配 | 佔據網格 | 否 |

## `cuda_ndt`：預設

CUDA 加速的 NDT 掃描匹配：比 CPU 匹配器快 1.3-1.6 倍，在 Jetson 上少用 57% 的 CPU，因此在 CPU 同時要跑感知與控制的車輛上成為預設值。套件 `cuda_ndt_matcher` 由 AutoSDV 而非上游 Autoware 維護，具有標準 NDT 的輸入與輸出介面。

它以 Rust 撰寫。建置時若缺少 Rust 工具鏈或 `colcon-cargo-ros2`，colcon 會**靜默地**略過它，便無物可啟動；參閱[安裝疑難排解](../getting-started/installation/recommended.md#建置成功後缺少-cuda_ndt_matcher)。它也需要 release 建置，`just build` 以 `--cargo-args --release` 達成；少了它，每個掃描約需 80 毫秒而非 5 毫秒。

## `ndt`：CPU 備援

Autoware 內建的 OpenMP NDT：相同演算法與地圖，不需 GPU。在沒有 CUDA 時使用，或用來判斷問題是否屬於 CUDA 路徑。

!!! warning "`pose_source_package` 與空值"

    `pose_source_package` 預設為 `auto`：`cuda_ndt` 對應 `cuda_ndt_matcher_launch`，其餘為內建的 Autoware NDT。只在接入第三方估測器時設定它。若要內建 NDT，請傳 `pose_source:=ndt`，而不是空的 `pose_source_package`，後者會被 `ros2 launch` 拒絕。

## `mcl`：2D 蒙地卡羅定位

以單一平面的 `LaserScan` 對 2D 佔據網格定位，而非以 3D 點雲對 PCD。在 Autoware 範例場地上以 NDT 為基準、五個亂數種子、三環掃描來源：**平均 0.789 公尺、p95 2.075 公尺、平均 |yaw| 0.0159 弧度**。

### 掃描介面約定

MCL 只消費**一個** `sensor_msgs/LaserScan`，座標系只要 TF 能連到 `base_link` 即可，本身不持有掃描幾何資訊。掃描由感測器套件產生，因為合適的實體平面取決於感測器與其安裝方式。

```bash
# 由感測器套件發佈掃描（正式運作）
play_launch launch autosdv_launch autosdv.launch.yaml \
  pose_source:=mcl map_path:=data/my_site

# 由 MCL 從 3D 點雲合成一份（僅供測試）
just coss logging-sim   # 接著針對 MCL 傳入 pose_source:=mcl scan_source:=test_pointcloud
```

`mcl_scan_normalizer` 會處理安裝位移。粒子濾波器把掃描視為*源自粒子姿態*，因此安裝在 `base_link` 前方 0.5 公尺的雷射座標系，否則會讓每一筆距離都偏差 0.5 公尺。

### 由 3D LiDAR 產生掃描資料

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  publish_scan:=true   # 另外加上 scan_ring，或 ring_min / ring_max
```

**使用少數幾環，而不是單一環。** 量測結果：

| 掃描來源 | 平均 | 種子間離散 | 通過率 | 平均 \|yaw\| |
|---|---|---|---|---|
| 厚片，0.30 公尺帶 | 0.821 m | 0.072 | 5/5 | 0.0339 rad |
| 單環 | 0.992 m | 0.317 | 3/5 | 0.0321 rad |
| **三環（70-72）** | **0.789 m** | **0.037** | **5/5** | **0.0159 rad** |

單環是完美的平面，但在 128 環的旋轉式 LiDAR 上太稀疏。三個相鄰的 VLS128 通道跨越 0.22 度（在 60 公尺處為 0.23 公尺），比它們勝過的厚片*更緊*，所以並未拿精確度換密度。

### 支援的感測器

**僅限旋轉式 LiDAR。** 環的抽取假設各環具有固定仰角，因此適用於 `vlp32c`，而不適用於套件中的固態 LiDAR：Robin-W 與 Cube1 的通道索引並不對應固定仰角，所以沒有任何一環是水平面，而且它們狹窄的視野本來就難以對 360 度網格做良好約束。這些感測器請走 3D NDT 路徑，或搭配原生的 2D LiDAR。

### 環的實測

0.11 度的通道間距屬於某一顆特定的 VLS128；請不要照抄本頁的環號：

```bash
python3 scripts/sensor/inspect_rings.py <bag> --topic <cloud> --height <mounting_h>
```

它會回報每個通道的仰角、指出水平的那一環，並在某一環朝上太多、打不到地面時提出警告，例如低底盤車輛被設定成把某一環對準天空。

### 地圖與診斷

MCL 需要 `occupancy_grid.yaml` 與其 `.pgm`，而不是 PCD：以 `just map grid-from-pcd` 或 `just map grid-from-bag` 建立，以 `just map check` 驗證；參閱[地圖](./maps.md)。正規化節點會回報掃描缺失、TF 缺失、整份掃描皆為非有限值，以及安裝偏離平面，這些失敗過去都是靜默的。

## 無地圖模式

這不是一種 `pose_source`，而是逃生出口，用於沒有地圖、也無法定位的室內場合：

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  use_mapless_mode:=true use_gnss:=false
```

它意味著不使用點雲地圖。

## 方法選擇

- **在車上、戶外、有 3D LiDAR**：`cuda_ndt`。
- **在沒有 CUDA 的筆電上**：`ndt`。
- **有 2D LiDAR，或有旋轉式 3D LiDAR 但只有平面圖**：`mcl`。

請在[記錄重播模擬](../tutorial/03-logging-simulation.md)中比較它們，因為每次執行的輸入都完全相同。

## 相關頁面

- [NDT 調校](./ndt-tuning.md)：姿態不對時該改什麼，以及你正在編輯哪一份參數檔
- [定位診斷](./localization-diagnostics.md)：收斂了嗎、品質如何
- [感測器能力對照表](../reference/hardware/sensor-capability-matrix.md)：哪一顆 LiDAR 餵得了哪一種方法
- [地圖](./maps.md)：每種方法需要什麼，以及如何建立
- [CUDA 點雲管線](./cuda-pipeline.md)
- [在車上執行](../running/on-the-vehicle.md)
