<!--
Translation Metadata:
- Source file: sensor-capability-matrix.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 感測器能力對照表

並排比較各款 LiDAR：各自發佈什麼，以及堆疊的哪個部分能使用它。它們的設定在 [LiDAR 感測器](../../guides/sensor-integration/lidar.md)中；選用它們的感測器組合在[使用感測器](../../guides/sensor-integration/using-sensors.md#感測器組合)中。

## LiDAR 硬體

| | Seyond Robin-W | Velodyne VLP-16 | Velodyne VLP-32C | Blickfeld Cube1 |
|---|---|---|---|---|
| `lidar_model` | `robin-w` | `vlp16` | `vlp32c` | `cube1` |
| 類型 | 固態 | 旋轉式 | 旋轉式 | 固態 |
| 水平視野 | 120° | 360° | 360° | 70° |
| 垂直視野 | 未經查證：25° 或 70° | 30°，Hi-Res 版本為 20° | 40° | 30° |
| 掃描線 | 192 | 16 | 32 | |
| 距離 | 200 m | 設定為 300 m | 設定為 300 m | 150 m |

「設定為」指的是參數檔中的 `max_range`，不是量測到的距離；其他距離與 Cube1 的視野是廠商數據。Robin-W 垂直視野的討論在 [LiDAR 感測器](../../guides/sensor-integration/lidar.md#垂直視野)中。

## LiDAR 驅動程式輸出

| | Seyond Robin-W | Velodyne VLP-16 | Velodyne VLP-32C | Blickfeld Cube1 |
|---|---|---|---|---|
| 驅動程式 | `seyond` | Nebula | Nebula | `blickfeld_driver` |
| 點的配置 | `PointXYZIRCAEDT` | `PointXYZIRCAEDT` | `PointXYZIRCAEDT` | 自有格式 |
| 每點時間 | 有 | 有 | 有 | 沒有 |
| `channel` 欄位 | 在掃描樣式中的位置 | 環，固定仰角 | 環，固定仰角 | |

## LiDAR 堆疊支援

| | Seyond Robin-W | Velodyne VLP-16 | Velodyne VLP-32C | Blickfeld Cube1 |
|---|---|---|---|---|
| 3D NDT（`ndt`、`cuda_ndt`） | 是 | 是 | 是 | 是 |
| 去畸變，`pointcloud_backend:=cuda` | 是 | 是 | 是 | 否，啟動時拒絕 |
| 供 `pose_source:=mcl` 使用的 2D 掃描 | 否 | 是 | 是 | 否 |

## 依需求選擇

| 你需要 | 使用 |
|---|---|
| 從頭到尾使用 CUDA 的感測與定位 | `robin-w`、`vlp16` 或 `vlp32c` |
| 對佔據網格進行 2D MCL | `vlp16` 或 `vlp32c`，或一顆 2D LiDAR |
| 用於建圖的全周視野 | `vlp16` 或 `vlp32c` |
