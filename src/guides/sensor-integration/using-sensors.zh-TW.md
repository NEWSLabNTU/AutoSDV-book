<!--
Translation Metadata:
- Source file: using-sensors.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 使用感測器

感測器組合、每台車選用哪一種，以及感測器發佈什麼。若要在車上啟動感測器並逐一檢查，請依照[感測器啟動](../../tutorial/08-bring-up-sensors.md)進行。

## 各車預設值

`vehicle_id` 會選擇 `src/param/autoware_individual_params/individual_params/config/<vehicle_id>/`，其中的 `autosdv.preset.yaml` 會設定感測器組合：

| `vehicle_id` | `sensor_suite` | `use_gnss` |
|---|---|---|
| `car_a` | `vlp16_zed` | `false` |
| `car_b` | `robin_zed` | `false` |
| `car_c` | `robin_zed` | `false` |

同一個資料夾的 `autosdv_sensor_kit/` 中放著該車的校正：

| 檔案 | 內容 |
|---|---|
| `sensors_calibration.yaml` | `base_link` 到 `sensor_kit_base_link` |
| `sensor_kit_calibration.yaml` | `sensor_kit_base_link` 到每個感測器座標系 |
| `imu_corrector.param.yaml` | 陀螺儀偏差與標準差 |

每個檔案開頭的註解會說明其數值是否在那台車上量測過。

## 感測器組合

`sensor_suite` 一次設定所有感測器（`autosdv_sensor_kit_launch/launch/sensing.launch.xml`）：

| `sensor_suite` | `lidar_model` | `camera_model` | `imu_source` | `gnss_receiver` | `use_gnss` | ZED 物件偵測 |
|---|---|---|---|---|---|---|
| `robin_zed` | `robin-w` | `zedxm` | `zed` | `ublox` | `true` | 開啟 |
| `vlp16_zed` | `vlp16` | `zedxm` | `zed` | `ublox` | `false` | 關閉 |
| `vlp32c_zed` | `vlp32c` | `zedxm` | `zed` | `ublox` | `true` | 開啟 |
| `vlp32c_zed_imu` | `vlp32c` | `none` | `zed` | `ublox` | `true` | 關閉 |
| `cube1_usb` | `cube1` | `usb` | `mpu9250` | `ublox` | `true` | 關閉 |
| `custom` | `vlp32c` | `zedxm` | `mpu9250` | `garmin` | `true` | 關閉 |

車輛的預設組態會覆寫感測器組合的 `use_gnss`，所以除非你傳入 `use_gnss:=true`，否則三台車的 GNSS 都是關閉的。`mpu9250` 是一顆外接 IMU，目前的車輛並未搭載：使用 `cube1_usb` 或 `custom` 時，請傳入 `imu_source:=zed`。`robin_zed_mpu` 與 `vlp32c_zed_mpu` 兩種組合與 `robin_zed` 及 `vlp32c_zed` 的差別只在那顆 IMU。

## 感測器覆寫

個別參數會覆寫感測器組合：

```bash
just launch "vehicle_id:=car_b use_gnss:=true"
just launch "vehicle_id:=car_b camera_model:=none"
just launch "vehicle_id:=car_a enable_zed_object_detection:=true"
```

這些參數與可用值在[選擇感測器](../../running/on-the-vehicle.md#選擇感測器)中。

## 主題

| 感測器 | 主題 | `header.frame_id` | 頻率 |
|---|---|---|---|
| Robin-W，原始 | `/sensing/lidar/iv_points` | `robin_w` | 10 Hz |
| VLP-16，原始 | `/sensing/lidar/velodyne_points` | `vlp16` | 10 Hz |
| VLP-32C，原始 | `/sensing/lidar/velodyne_points` | `vlp32c` | 10 Hz |
| Cube1，原始 | `/sensing/lidar/bf_lidar/points_raw` | `cube1` | |
| 任何 LiDAR，前處理後 | `/sensing/lidar/concatenated/pointcloud` | `base_link` | 與原始頻率相同 |
| ZED 影像 | `/sensing/camera/zedxm/rgb/color/rect/image` | | 開啟物件偵測時 15 Hz，否則 30 Hz |
| ZED IMU，原始 | `/sensing/camera/zedxm/imu/data` | | 約 100 Hz |
| IMU，已修正 | `/sensing/imu/imu_data` | | 與原始頻率相同 |
| u-blox 定位解 | `/sensing/gnss/ublox/nav_sat_fix` | `gnss_base_link` | 設定為 10 Hz |
| 地圖座標系中的 GNSS 姿態 | `/sensing/gnss/pose_with_covariance` | | |
| 輪速 | `/vehicle/status/velocity_status` | `base_link` | 20 Hz |

ZED 只在有人訂閱影像時才發佈它。

## 相關頁面

- 各感測器：[LiDAR](./lidar.md)、[相機](./camera.md)、[IMU](./imu.md)、[GNSS](./gnss.md)
- [感測器能力對照表](../../reference/hardware/sensor-capability-matrix.md)：並排比較各款 LiDAR
- [感測器疑難排解](./troubleshooting.md)
- [新增感測器](./adding-sensor.md)
