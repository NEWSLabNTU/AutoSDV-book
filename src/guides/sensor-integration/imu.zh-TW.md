<!--
Translation Metadata:
- Source file: imu.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# IMU 感測器

各車使用 ZED X Mini 內建的 IMU（`imu_source:=zed`）：加速度計與陀螺儀，以 100 Hz 發佈。

## 資料流

| 步驟 | 節點 | 發佈 |
|---|---|---|
| 1 | ZED driver | `/sensing/camera/zedxm/imu/data` |
| 2 | `imu_corrector` | `/sensing/imu/imu_data` |
| 3 | `gyro_odometer` | 供 EKF 融合的 twist |

`imu_corrector` 會減去該車的陀螺儀偏差。`pointcloud_backend:=cuda` 的點雲去畸變也會讀取 `/sensing/imu/imu_data`。

## 參數

| 設定 | 檔案 |
|---|---|
| 發佈頻率，`sensors.sensors_pub_rate: 100.`（最高 400） | `zed_wrapper/config/common_stereo.yaml` |
| 陀螺儀偏差與標準差 | 該車的 `autosdv_sensor_kit/imu_corrector.param.yaml` |
| IMU 主題的 Reliable QoS | `autosdv_sensor_kit_launch/config/zed_imu_qos.yaml` |
| 關閉相機串流，用於 `camera_model:=none` | `autosdv_sensor_kit_launch/config/zed_imu_minimal.yaml` |

該車的 `imu_corrector.param.yaml` 位於 `src/param/autoware_individual_params/individual_params/config/<vehicle_id>/` 中。它開頭的註解會說明偏差是否在那台車上量測過。

## 座標系

訊息位於座標系 `zedxm_imu_link` 中。到它的轉換由 ZED 驅動程式發佈（`sensors.publish_imu_tf`），發佈在 `/tf` 上；相機只為了 IMU 而執行時，則發佈在 `/tf_static` 上。它不在 `sensor_kit_calibration.yaml` 中。沒有那個轉換，`imu_corrector` 會丟棄每一則訊息。

`gyro_bias_estimator` 也會執行，並回報陀螺儀偏差的診斷。

當原始主題有資料而 `/sensing/imu/imu_data` 沒有時，參閱[感測器疑難排解](./troubleshooting.md#imu)。
