<!--
Translation Metadata:
- Source file: overview.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 車輛控制總覽

車輛介面把 Autoware 的控制命令轉換成馬達與轉向的 PWM，並把車輛的速度、轉向、檔位與模式回報給 Autoware。它位於 [`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a)，分成三個套件：

| 套件 | 內容 |
|---|---|
| `autosdv_vehicle_description` | 車輛模型及其幾何 `config/vehicle_info.param.yaml` |
| `autosdv_vehicle_launch` | `launch/vehicle_interface.launch.xml`，啟動下列節點 |
| `autosdv_vehicle_interface` | 各節點及其參數 `params/*.yaml` |

若要逐步校正、駕駛並調校一台車，請依照[車輛致動與速度控制](../../tutorial/09-drive-the-vehicle.md)進行。

## 命令路徑

![命令如何到達車輪：control_cmd 到 actuator_node，經由 I2C 到 PCA9685，通道 0 接 ESC 與馬達，通道 1 接轉向伺服；KY-003 霍爾感測器供應 velocity_report_node，其速度送往致動器與 Autoware；steering_status_node 則回傳命令值](../../figures/diagrams/command-path.webp)

1. 規劃模組發佈一條軌跡。
2. Autoware 的軌跡追隨器把它轉換成目標速度與輪胎角度。
3. `vehicle_cmd_gate` 選擇命令來源、套用自己的限制，並發佈 `/control/command/control_cmd`。
4. `actuator_node` 每秒 100 次把命令轉換成兩個 PWM 計數，並寫入 PCA9685。

致動器只使用命令中的速度與輪胎角度，會忽略加速度欄位。

## 節點

所有節點都在 `/autosdv` 命名空間中執行。

| 節點 | 頻率 | 作用 | 參數 |
|---|---|---|---|
| `actuator_node` | 100 Hz | 速度控制、轉向換算、安全停車、PWM 輸出 | `actuator.yaml`、`vehicle_info.param.yaml`、該車的檔案 |
| `velocity_report_node` | 20 Hz | 由霍爾感測器得出輪速 | `velocity_report.yaml` |
| `steering_status_node` | 30 Hz | 重新發佈命令的輪胎角度 | `steering_status.yaml`、`vehicle_info.param.yaml` |
| `gear_manager_node` | 30 Hz | 檔位狀態，由馬達 PWM 與速度推斷 | `gear_manager.yaml`、`actuator.yaml`、該車的 `actuator.param.yaml` |
| `control_mode_manager_node` | 10 Hz | 控制模式狀態與模式服務 | `control_mode_manager.yaml` |
| `signal_manager_node` | 10 Hz | 方向燈與危險警示燈狀態（模擬的：車上沒有燈） | `signal_manager.yaml` |

## 主題

| 主題 | 型別 | 方向 |
|---|---|---|
| `/control/command/control_cmd` | `autoware_control_msgs/msg/Control` | 輸入 |
| `/control/command/gear_cmd` | `autoware_vehicle_msgs/msg/GearCommand` | 輸入 |
| `/control/command/turn_indicators_cmd` | `autoware_vehicle_msgs/msg/TurnIndicatorsCommand` | 輸入 |
| `/control/command/hazard_lights_cmd` | `autoware_vehicle_msgs/msg/HazardLightsCommand` | 輸入 |
| `/control/command/emergency_cmd` | `tier4_vehicle_msgs/msg/VehicleEmergencyStamped` | 輸入 |
| `/system/fail_safe/mrm_state` | `autoware_adapi_v1_msgs/msg/MrmState` | 輸入 |
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | 輸出，同時是致動器的輸入 |
| `/vehicle/status/steering_status` | `autoware_vehicle_msgs/msg/SteeringReport` | 輸出 |
| `/vehicle/status/gear_status` | `autoware_vehicle_msgs/msg/GearReport` | 輸出 |
| `/vehicle/status/control_mode` | `autoware_vehicle_msgs/msg/ControlModeReport` | 輸出 |
| `/vehicle/status/turn_indicators_status` | `autoware_vehicle_msgs/msg/TurnIndicatorsReport` | 輸出 |
| `/vehicle/status/hazard_lights_status` | `autoware_vehicle_msgs/msg/HazardLightsReport` | 輸出 |

致動器的除錯主題列在[控制細節](./control-details.md#除錯主題)。

## 啟動

車輛介面會隨完整堆疊啟動。`launch_vehicle:=false` 會略過它：

```bash
just launch vehicle_id:=car_b launch_vehicle:=false
```

單獨啟動它：

```bash
source install/setup.bash
play_launch launch autosdv_vehicle_launch vehicle_interface.launch.xml vehicle_id:=car_b
```

以下是 `vehicle_interface.launch.xml` 的參數。`just launch` 只轉送 `vehicle_id`，所以其餘參數適用於直接啟動，或會把它們往下傳的啟動檔。

| 參數 | 預設 | 意義 |
|---|---|---|
| `vehicle_id` | 無，必填 | 實體車：`car_a`、`car_b`、`car_c` |
| `hardware` | `real` | `sim` 以 RC 模擬器取代 PCA9685 與霍爾感測器 |
| `is_simulation` | `false` | `true` 會計算 PWM，但不寫出任何東西 |
| `speed_controller_class` | `autosdv_vehicle_interface.speed_controller:AckermannSpeedPID` | [速度控制器外掛](./control-details.md#速度控制器外掛) |
| `speed_controller_params` | 空 | 外掛的參數，以字串形式的 YAML 對應表表示 |
| `speed_controller_dt_source` | `velocity_report` | 控制器收到的時間步長：`velocity_report` 或 `loop` |
| `emergency_stop_on_any_mrm` | `false` | `true` 會在每一次 MRM 都煞車，包括舒適停車 |
| `actuator_param_overrides` | `actuator.yaml` | 在 `actuator.yaml` 之後、該車的檔案之前載入的參數檔 |
| `actuator_log_level` | `info` | 致動器的日誌等級 |

## 各車檔案

各實體車之間的差異存放在 `src/param/autoware_individual_params/individual_params/config/<vehicle_id>/`：

| 檔案 | 內容 |
|---|---|
| `autosdv_vehicle/actuator.param.yaml` | ESC 的 PWM 點，以及伺服的中心、兩端、比例與死區 |
| `autosdv_vehicle/speed_controller.param.yaml` | 該車的速度控制器調校；在調校之前是空的 |
| `autosdv.preset.yaml` | 啟動預設值：感測器套件、車輛模型、感測器組合、GNSS |
| `autosdv_sensor_kit/` | 感測器校正與 IMU 偏差 |

致動器依序載入 `actuator.yaml`、`vehicle_info.param.yaml`、`actuator_param_overrides`、該車的 `actuator.param.yaml`，最後是它的 `speed_controller.param.yaml`。以最後載入的檔案為準。

`car_a`、`car_b` 與 `car_c` 是實體車，`sim` 與 `twin` 是模擬車。沒有 `vehicle_id` 時致動器會拒絕啟動，因為各車停止的 PWM 計數不同，用錯值會讓車子開動而不是停下。

## 控制模式

`control_mode_manager_node` 會推斷它在 `/vehicle/status/control_mode` 上回報的模式：

| 模式 | 值 | 回報時機 |
|---|---|---|
| `NOT_READY` | 6 | 最初 3 s 內（`startup_delay`），或尚未收到任何控制命令 |
| `AUTONOMOUS` | 1 | 過去 2 s 內（`command_timeout`）收到過控制命令 |
| `MANUAL` | 4 | 透過服務要求了手動模式 |
| `DISENGAGED` | 5 | 命令不再送達 |

服務接受 `AUTONOMOUS`（1）或 `MANUAL`（4）：

```bash
ros2 service call /control/control_mode_request \
  autoware_vehicle_msgs/srv/ControlModeCommand "{mode: 4}"
```

這個模式是提供給 Autoware 的狀態。**致動器不會讀取它**，所以要求 `MANUAL` 並不會讓馬達停下。這個模式也不會跟著把車輪交給遙控器的[切換開關](../../reference/hardware/wiring-diagrams.md#訊號與資料)改變。

## 安全停車

安全停車永遠優先於速度控制器。只要車速高於 `brake_threshold`（0.2 m/s），它就套用 `brake_pwm`，最多 1.5 s（`override_brake_duration`），之後保持空檔。

| 原因 | 條件 | `actuator.yaml` 中的參數 |
|---|---|---|
| 沒有控制命令 | 0.3 s 沒有可用的命令；轉向也會置中 | `control_cmd_timeout` |
| 過時的控制命令 | 時間戳記與節點時鐘相差超過 0.5 s，因此命令被丟棄 | `control_cmd_max_stamp_age` |
| 沒有速度回報 | 0.5 s 沒有回報 | `velocity_timeout` |
| 車輪沒有轉動 | 馬達以高於 `forward_start_pwm` 10 個計數驅動了 1 s，而速度讀數低於 0.05 m/s | `wheel_speed_check_*` |
| 來自 Autoware 的緊急狀態 | `vehicle_cmd_gate` 的 `emergency_cmd`，或是緊急停車或失敗的 MRM | `enable_emergency_input` |
| 控制器錯誤 | 外掛引發例外，或傳回不是數字的值 | `controller_fault_holdoff`、`controller_max_faults` |

- 每種停車都會在原因消失時解除，但有兩個例外。車輪沒有轉動的停車會保持到命令已連續 1 s 為停止為止。控制器在三次錯誤之後會一直停用，直到節點重新啟動。
- 車輪轉動檢查需要該車的 `forward_start_pwm`。Car B 允許 3 s。
- 正常結束時，致動器會寫入空檔並讓轉向置中。**在 `kill -9` 或電腦當機之後，它無法這麼做**：PCA9685 會繼續送出最後的脈衝。請把遙控器放在伸手可及之處，並參閱[切換開關](../../reference/hardware/wiring-diagrams.md#訊號與資料)。

Autoware 自己的停車機制在[最小風險操作](../mrm.md)。

## 速度限制

`autosdv_speed_limit` 限制規劃器所要求的速度：隨附設定為 3 km/h，最高 10 km/h（[`src/planning/autosdv_speed_limit/config/`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config) 中的 `max_speed_kmh`）。它作用於規劃，所以直接發佈 `/control/command/control_cmd` 的工具會繞過它。`vehicle_cmd_gate` 以 Autoware 的限制（25 m/s）執行，對這種尺寸的車沒有約束作用；這些限制位於 [`src/launcher/autosdv_launch/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml)。致動器會把輪胎角度限制在 `max_steer_angle`，即 0.349 rad。

## 轉向回饋

!!! warning "`steering_status` 是命令，不是量測值"

    **車上沒有轉向角感測器。** `steering_status_node` 取得命令的輪胎角度，把它限制在 `max_steer_angle`，套用 0.1 s 的一階延遲（`steering_response_time`），然後發佈結果。沒有任何東西在觀察車輪。

後果：

- **橫向控制器沒有回饋。** Autoware 的 MPC 把這個主題當作目前的轉向讀取，所以它看不見伺服延遲、死區、飽和與連桿間隙。在控制器自己的狀態中看似穩定的增益，在車上不一定穩定。
- **在未接合自動駕駛時錄製的任何 bag 中，它的讀數都是 0**，因為沒有命令可以回傳。手動駕駛的錄製檔無法驗證轉向幾何。

比較這兩者：

```bash
ros2 topic echo /control/command/control_cmd --field lateral.steering_tire_angle
ros2 topic echo /vehicle/status/steering_status --field steering_tire_angle
```

輪胎角度可以由橫擺角速度與速度估計，但目前沒有接上這項功能。量測結果與限制在 [`steering-status-has-no-feedback.md`]([[ autosdv_src ]]/docs/reports/steering-status-has-no-feedback.md)。

## 相關頁面

- [硬體細節](./hardware.md)：PWM 板、ESC、伺服與速度感測器
- [控制細節](./control-details.md)：演算法與參數
- [調校與測試](./tuning-and-testing.md)：測試工具與疑難排解
