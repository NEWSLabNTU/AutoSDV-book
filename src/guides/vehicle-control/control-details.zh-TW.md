<!--
Translation Metadata:
- Source file: control-details.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 控制細節

車輛介面的演算法與參數。它把目標速度與輪胎角度轉換成 PWM；追隨軌跡則是 Autoware 軌跡追隨器的工作。

預設值位於 [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_interface/params/actuator.yaml`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/blob/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_interface/params/actuator.yaml)。各車自己的檔案會覆寫它們；參閱[各車檔案](./overview.md#各車檔案)。

## 縱向控制

### 模式

在每個週期（100 Hz），致動器會由上而下依照這張表選出一個模式。令 $v^*$ 為目標速度，$v$ 為量測速度：

| 模式 | 條件 | 馬達 PWM |
|---|---|---|
| `override_brake` | [安全停車](./overview.md#安全停車)，仍在移動 | `brake_pwm` |
| `override_neutral` | 安全停車，已停止或已超過煞車時間 | `init_pwm` |
| `waiting` | 尚未有命令或速度回報 | `init_pwm` |
| `brake` | $v^*$ 接近零，$v$ 高於 `brake_threshold` | `brake_pwm` |
| `full_stop` | $v^*$ 與 $v$ 都接近零 | `init_pwm` |
| `coast` | $v^*$ 接近零，$v$ 介於兩個門檻之間 | `init_pwm` |
| `deadband_hold` | 速度誤差低於 `velocity_deadband` | 上一個 PWM |
| `active` | 其他情況 | 速度控制器的輸出，限制在 `min_pwm` 與 `max_pwm` 之間 |

「接近零」是指低於 `full_stop_threshold`。速度控制器只在 `active` 中執行，所以在停止命令下，它的積分不會驅動車子。

| 參數 | 預設 | 意義 |
|---|---|---|
| `rate` | 100.0 Hz | 控制迴路頻率 |
| `full_stop_threshold` | 0.1 m/s | 低於此值的速度視為零 |
| `brake_threshold` | 0.2 m/s | 目標為零時，高於此速度會煞車 |
| `velocity_deadband` | 0.0 m/s | 預設值會關閉 `deadband_hold` |
| `min_pwm`、`max_pwm` | 360、470 | 馬達限幅 |
| `init_pwm`、`brake_pwm` | 370、340 | 空檔與煞車；[逐車設定](./hardware.md#馬達-esc) |

安全停車的參數：

| 參數 | 預設 |
|---|---|
| `control_cmd_timeout` | 0.3 s |
| `control_cmd_max_stamp_age` | 0.5 s（0 為關閉） |
| `velocity_timeout` | 0.5 s（0 為關閉） |
| `override_brake_duration` | 1.5 s |
| `enable_emergency_input` | `true` |
| `wheel_speed_check_enabled` | `true` |
| `wheel_speed_check_pwm_margin` | 高於 `forward_start_pwm` 10 個計數 |
| `wheel_speed_check_time` | 1.0 s |
| `wheel_speed_check_min_speed` | 0.05 m/s |
| `controller_fault_holdoff` | 1.0 s |
| `controller_max_faults` | 3 |
| `neutral_write_timeout` | 0.5 s |

其中只有 `wheel_speed_check_enabled` 在節點執行期間修改也會生效。

### 速度控制器

預設的控制器 `AckermannSpeedPID` 是以空檔為中心的 PID。令 $e = v^* - v$，空檔 $n$ = `init_pwm`，$m$ 為限幅範圍的一半（55 個計數）：

$$
\mathrm{PWM} = n + \mathrm{clip}_{\pm m}\left(K_p e + K_i \int e\,dt - K_d \dot v\right)
$$

- $v$ 會先通過低通濾波器（係數 0.3，寫死在程式碼中）。
- 微分作用於量測速度而不是誤差，並經過低通濾波。
- 積分限制在 `integral_limit` 之內，並在輸出飽和時停止累積。
- 輸出最多為 $n$ + 55，所以到不了 `max_pwm`。外掛參數 `max_pwm_offset` 會提高這個上限。
- 沒有前饋：若沒有下述的補償，就由積分帶著命令從空檔穿過 ESC 的死區。
- 安全停車會重設控制器。

| 參數 | 預設 | 意義 |
|---|---|---|
| `kp_speed` | 12.0 | 比例增益，每 m/s 的計數 |
| `ki_speed` | 10.0 | 積分增益 |
| `kd_speed` | 0.001 | 微分增益 |
| `integral_limit` | 50.0 | 積分項的最大值，以計數表示 |
| `enable_conditional_integration` | `true` | 飽和時停止積分 |
| `derivative_filter_alpha` | 0.15 | 微分的低通係數；越低越平滑 |
| `esc_deadzone_compensation` | `false` | 見下文 |
| `drive_floor_pwm` | 0 | 移動時的最低 PWM；0 表示 `forward_hold_pwm` + 1 |

Car C 設定 `ki_speed` 6.0、`esc_deadzone_compensation` `true` 與 `drive_floor_pwm` 397。Car A 與 B 使用預設值。

**時間步長。** 當 `speed_controller_dt_source` 為預設值 `velocity_report` 時，控制器收到的是距離上一次速度回報的時間，而不是迴路週期。速度回報以 20 Hz 送達，而迴路以 100 Hz 執行，所以積分的成長速度大約是 `ki_speed` 所示的三倍。`loop` 則會傳入迴路週期。

### ESC 死區補償

在 `forward_hold_pwm` 與 `forward_start_pwm` 之間，停著的車保持停止，移動中的車保持移動。PID 穿越這個區間時會突然前衝、退回、滑行，然後不斷重複。對於正的目標，`esc_deadzone_compensation` 可以避免這個循環：

- 從靜止開始時，命令從 `forward_start_pwm` 開始。
- 一旦開始移動，PID 就從 `drive_floor_pwm` 往上運作，絕不會低於它。

它需要兩個門檻都已量測，而且 `drive_floor_pwm` 必須嚴格介於兩者之間。否則致動器會拒絕啟動。

### ESC 狀態與倒車

致動器會由自己送出的命令追蹤 [ESC 的狀態](./hardware.md#馬達-esc)，並發佈到 `/autosdv/actuator_node/debug/esc_state`：`locked`、`forward`、`arming`、`armed`，或是在該車的門檻沒有設定時為 `unmodelled`。

- 它的初始狀態是 `armed`，因為先前的手動測試可能讓 ESC 停在這個狀態。第一次前進驅動會清除它。
- 在 `armed` 時，除非目標速度為負，否則低於 `reverse_stop_pwm` 的命令會被換成空檔。
- 它從不執行備妥程序，所以堆疊不會刻意倒車。

啟動時，它會拒絕有下列情況的車輛檔案：

- `brake_pwm` 或 `min_pwm` 等於或低於 `reverse_arm_pwm`。
- `init_pwm` 不在 `reverse_stop_pwm` 與 `forward_start_pwm` - 1 之間。
- `forward_hold_pwm` 不在 `init_pwm` 與 `forward_start_pwm` - 1 之間。
- `reverse_start_pwm` 沒有低於 `reverse_stop_pwm`。

門檻為 0 表示未量測，並會略過它的檢查。

### 速度控制器外掛

`speed_controller_class` 以 `package.module:Class` 的形式指定一個 Python 類別。該類別需要：

| 方法 | 呼叫時機 |
|---|---|
| `__init__(params)` | 一次，帶入 PWM 點、增益與 `speed_controller_params` |
| `update(target_speed, measured_speed, dt)` | 在 `active` 中的每個週期；傳回一個 PWM 計數 |
| `reset()` | 每次安全停車之後 |

致動器會對輸出限幅，並在它外圍套用每一種安全停車。無法載入該類別時，致動器會拒絕啟動。`speed_controller_params` 可由 `just sim rc` 與路徑點追隨器的啟動檔傳到車輛介面，但 `just launch` 不行。在車上請改為編輯 `speed_controller.param.yaml`。若要在沒有車的情況下嘗試控制器，請使用 [RC 模擬器](../rc-simulator.md)。

## 橫向控制

轉向是開迴路的：車上沒有轉向角感測器，致動器也不讀取 IMU。每個週期：

1. 命令的輪胎角度會限制在 `max_steer_angle` 之內。
2. 它通過低通濾波器（係數 0.3，寫死在程式碼中）。
3. Ackermann 模型算出兩個前輪的角度，並以它們的平均值驅動伺服。令軸距為 $L$、輪距為 $T$，且 $R = L / \tan|\delta|$：

    $$
    \bar\delta = \tfrac{1}{2}\left(\arctan\frac{L}{R - T/2} + \arctan\frac{L}{R + T/2}\right)
    $$

4. 平均值會換算成計數，並限制在 `min_steer` 與 `max_steer` 之間：

    ```
    pwm = init_steer + int(average_angle * tire_angle_to_steer_ratio)
    ```

設定了 `steer_deadband` 時，小於 `steer_deadband_min_angle` 的角度會保持置中，較大的角度則從死區的邊緣開始。控制命令中斷時，轉向會回到中心。

| 參數 | 預設 | 檔案 |
|---|---|---|
| `init_steer` | 489 | `actuator.yaml`，[逐車設定](./hardware.md#轉向伺服) |
| `min_steer`、`max_steer` | 439、539 | `actuator.yaml`，逐車設定 |
| `tire_angle_to_steer_ratio` | -1000.0 計數/rad | `actuator.yaml`，逐車設定 |
| `steer_deadband` | 0 個計數 | `actuator.yaml`，逐車設定 |
| `steer_deadband_min_angle` | 0.01 rad | `actuator.yaml` |
| `max_steer_angle` | 0.349 rad | `vehicle_info.param.yaml` |
| `wheel_base` | 0.319 m | `vehicle_info.param.yaml` |
| `wheel_tread` | 0.263 m | `vehicle_info.param.yaml` |

## 無作用的參數

`actuator.yaml` 也設定了 `velocity_measurement_filter_alpha`、`velocity_command_filter_alpha`、`pwm_output_alpha` 與 `steering_speed`。節點會載入它們，但沒有任何輸出取決於它們。更改它們不會有任何作用。

## 速度估計

`velocity_report_node` 對後輪上的磁鐵計時。速度是最近 `speed_window` 秒內的磁鐵所涵蓋的距離，除以它們橫跨的時間：

$$
v = \frac{(N - 1)\,\pi d / M}{t_N - t_1}
$$

其中 $d$ 是車輪直徑，$M$ 是每轉的磁鐵數，$N$ 是計到的磁鐵數，至少為 `min_edges`。

- 停止之後，在 `min_edges` 顆磁鐵經過之前，速度讀數都是 0。
- 它最快只以 `max_accel` 上升，所以在磁鐵上來回晃動的車輪不會被讀成速度。
- 磁鐵比預期晚到時，回報的速度會立刻下降。
- 0.5 s 沒有磁鐵之後，讀數為 0。

| `velocity_report.yaml` 中的參數 | 預設 | 意義 |
|---|---|---|
| `pin` | 16 | 訊號腳位，BOARD 編號 |
| `wheel_diameter` | 10.5 cm | 後輪 |
| `markers_per_rotation` | 12 | 每轉的磁鐵數 |
| `rate` | 20.0 Hz | 回報頻率 |
| `speed_window` | 0.3 s | 速度取平均的時間 |
| `min_edges` | 3 | 得出速度所需的最少磁鐵數 |
| `max_accel` | 3.0 m/s² | 回報速度的最快上升率 |
| `burst_gap` | 0.003 s | 結束一串邊緣的安靜時間 |
| `active_level` | 0 | 表示有磁鐵的電位 |
| `gap_median_window` | 3 | 只在 `speed_window` 為 0 時使用 |

## 除錯主題

全部位於 `/autosdv/actuator_node/debug/` 之下。`enable_debug_publishing`（預設 `true`）控制前三個。

| 主題 | 內容 |
|---|---|
| `pwm_values` | `data[0]` 馬達 PWM、`data[1]` 轉向 PWM |
| `pid_values` | `data[0]` 目標速度、`[1]` 量測速度、`[2]` 目標輪胎角度、`[3]` 套用的平均角度、`[4]` P、`[5]` I、`[6]` D、`[7]` 相對於空檔的偏移 |
| `control_values` | `data[0]` 相對於空檔的偏移、`data[1]` 在目標為後退時為 1 |
| `mode` | 模式，附上安全停車的原因：`override_brake:command_timeout` |
| `esc_state` | ESC 狀態 |

原因有 `emergency`、`command_timeout`、`velocity_timeout`、`controller_fault` 與 `wheel_speed`。`gear_manager_node` 會讀取 `pwm_values`，所以檔位狀態需要開啟除錯發佈。`mode` 與 `esc_state` 在變更時才發佈，並為較晚加入的訂閱者保留；在 `ros2 topic echo` 加上 `--qos-durability transient_local` 就能看到目前的值。

## 相關頁面

- [車輛控制總覽](./overview.md)：節點、主題與安全停車
- [硬體細節](./hardware.md)：各車的量測值
- [調校與測試](./tuning-and-testing.md)：工具與疑難排解
