<!--
Translation Metadata:
- Source file: localization-methods.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 定位方法

`pose_source` 決定 AutoSDV 如何估測自己的位置。

```bash
play_launch launch autosdv_launch autosdv.launch.yaml pose_source:=ndt
```

## 方法比較

| `pose_source` | 估測依據 | 需要的地圖產物 | 需要 GPU |
|---------------|---------|---------------|----------|
| `cuda_ndt`*（預設）* | 3D LiDAR 掃描對點雲地圖做匹配 | PCD | 是 |
| `ndt` | 同上，但在 CPU 上 | PCD | 否 |
| `mcl` | 單一 2D `LaserScan` 對佔據網格做匹配 | 佔據網格 | 否 |

在有 3D LiDAR 的車上使用 `cuda_ndt`，在沒有 CUDA 的機器上使用 `ndt`；有 2D LiDAR，或有旋轉式 3D LiDAR 但只有平面圖時，使用 `mcl`。請在[記錄重播模擬](../tutorial/03-logging-simulation.md)中比較它們，因為每次執行的輸入都完全相同。

## `cuda_ndt`：預設

CUDA 加速的 NDT 掃描匹配，由 AutoSDV 維護，具有標準 NDT 的介面：比 CPU 匹配器快 1.3-1.6 倍，在 Jetson 上少用 57% 的 CPU，把 CPU 留給感知與控制。

它以 Rust 撰寫。建置時若缺少 Rust 工具鏈或 `colcon-cargo-ros2`，colcon 會**靜默地**略過它，便無物可啟動；參閱[安裝疑難排解](../getting-started/installation/recommended.md#建置成功後缺少-cuda_ndt_matcher)。它也需要 release 建置，`just build` 以 `--cargo-args --release` 達成；少了它，每個掃描約需 80 毫秒而非 5 毫秒。

## `ndt`：CPU 備援

Autoware 內建的 OpenMP NDT：相同演算法與地圖，不需 GPU。在沒有 CUDA 時使用，或用來判斷問題是否屬於 CUDA 路徑。

!!! warning "`pose_source_package` 與空值"

    `pose_source_package` 預設為 `auto`，由 `pose_source` 推導；只在接入第三方估測器時設定它。若要內建 NDT，請傳 `pose_source:=ndt`，而不是空的 `pose_source_package`，後者會被 `ros2 launch` 拒絕。

## `mcl`：2D 蒙地卡羅定位

以單一平面的 `LaserScan` 對 2D 佔據網格定位。在 Autoware 範例場地上以 NDT 為基準，使用三環掃描時，平均位置誤差為 0.789 公尺，航向誤差為 0.0159 弧度。

### 掃描介面約定

MCL 只消費**一個** `sensor_msgs/LaserScan`，座標系只要 TF 能連到 `base_link` 即可。掃描由感測器套件產生，因為合適的實體平面取決於感測器與其安裝方式；`mcl_scan_normalizer` 會修正雷射相對於 `base_link` 的位移。

```bash
# 由感測器套件發佈掃描（正式運作）
play_launch launch autosdv_launch autosdv.launch.yaml \
  pose_source:=mcl map_path:=data/my_site

# 由 MCL 從 3D 點雲合成一份（僅供測試）
just coss logging-sim   # 接著針對 MCL 傳入 pose_source:=mcl scan_source:=test_pointcloud
```

### 由 3D LiDAR 產生掃描資料

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  publish_scan:=true   # 另外加上 scan_ring，或 ring_min / ring_max
```

**使用少數幾個相鄰的環，而不是單一環。** 在範例場地上，三環的平均誤差為 0.789 公尺，五個種子全數通過；單環太稀疏，平均 0.992 公尺，只有三個通過。那是 128 環的 VLS128，相鄰三環只跨 0.22°。16 環的 VLP-16 環與環相隔 1.33°（Hi-Res）或 2°，一組環就遠非平面；啟動檔接受 VLP-16，但 MCL 尚未在 VLP-16 上量測過。請從 `inspect_rings.py` 回報最接近水平的那一環開始。

只有旋轉式 LiDAR 的環具有固定仰角。Robin-W 與 Cube1 的通道索引並不對應仰角，而且它們狹窄的視野難以約束 MCL；這些感測器請搭配 NDT，或搭配原生的 2D LiDAR。

合適的環取決於感測器與其安裝方式，因此請實測，而不要照抄某個環號：

```bash
python3 scripts/sensor/inspect_rings.py <bag> --topic <cloud> --height <mounting_h>
```

它會回報每個通道的仰角、指出水平的那一環，並在某一環朝上太多、打不到地面時提出警告。

### 地圖與診斷

MCL 需要 `occupancy_grid.yaml` 與其 `.pgm`，而不是 PCD；參閱[地圖](./maps.md#佔據網格產生)。正規化節點會回報掃描缺失、TF 缺失、整份掃描皆為非有限值，以及安裝偏離平面。

## 無地圖模式

用於沒有地圖、也無法定位的室內場合：

```bash
play_launch launch autosdv_launch autosdv.launch.yaml \
  use_mapless_mode:=true use_gnss:=false
```

## 相關頁面

- [NDT 調校](./ndt-tuning.md)：姿態不對時該改什麼
- [定位診斷](./localization-diagnostics.md)：收斂了嗎、品質如何
- [地圖](./maps.md)：每種方法需要什麼，以及如何建立
