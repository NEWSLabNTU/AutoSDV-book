<!--
Translation Metadata:
- Source file: presets.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 預設組態

預設組態是一次設定多個參數預設值的啟動檔；命令列仍會覆寫它。

```bash
# 融合預設組態，但不含交通號誌
just launch "vehicle_id:=my_car perception_preset:=camera_lidar_fusion use_traffic_light_recognition:=false"
```

| 預設組態參數 | 預設值 | 檔案 |
|---|---|---|
| `perception_preset` | `lidar_only` | `config/perception/preset/<name>_preset.yaml` |
| `localization_preset` | `default` | `config/localization/preset/<name>_preset.yaml` |
| `vehicle_id` | *（必填）* | 該車的 `autosdv.preset.yaml`；參閱[各車預設值](sensor-integration/using-sensors.md#各車預設值) |

`config/` 位於 [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch) 中。

## 感知預設組態

| 參數 | `lidar_only` *（預設）* | `camera_lidar_fusion` | `minimal` |
|---|---|---|---|
| `perception_mode` | `lidar` | `camera_lidar_fusion` | `lidar` |
| `use_traffic_light_recognition` | `false` | `true` | `false` |
| `use_detection_by_tracker` | `false` | `true` | `false` |
| `use_image_segmentation_based_filter` | `false` | `true` | `false` |
| `use_pointcloud_map` | `true` | `true` | `false` |
| `use_multi_channel_tracker_merger` | `false` | 未設定 | 未設定 |

- **`lidar_only`** 會把分群後的 LiDAR 點以 `UNKNOWN` 物件送到追蹤器（`use_multi_channel_tracker_merger: false`，只在此設定）。
- **`camera_lidar_fusion`** 需要一台可正常運作的相機。
- **`minimal`** 供開發與除錯使用。
- 使用 `pose_source:=mcl` 時以及在無地圖模式下，`use_pointcloud_map` 會被強制設為 `false`。

若要關閉感知，請用 `launch_perception:=false`，而不是預設組態。

## 定位預設組態

| 預設組態 | `twist_source` | 需要 |
|--------|----------------|-------|
| `default` | `gyro_odom` | IMU 與輪速 |
| `eagleye` | `eagleye` | 可用的 GNSS 定位解，所以各車上需 `use_gnss:=true` |
| `indoor` | `gyro_odom` | 房間或走廊的地圖；請同時加上 `pose_source:=ndt` |

這些選擇的是 **twist**（速度）估測器；`indoor` 另外從 `config/localization/indoor/` 載入小型場地的 NDT 與輸入濾波器設定。姿態估測器是 `pose_source`；參閱[定位方法](localization-methods.md)。

## 自訂預設組態

1. 在同一個目錄中複製一個預設組態，例如複製成 `custom_preset.yaml`（`_preset.yaml` 後綴是查找規則的一部分），並更改其預設值。
2. 執行一次 `just build` 安裝新檔案；之後的編輯不需要建置。
3. 以 `perception_preset:=custom` 選取它。

以 `play_launch resolve` 檢查它解析後的結果，如[參數語法](../running/on-the-vehicle.md#參數語法)所示。
