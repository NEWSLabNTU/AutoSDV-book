<!--
Translation Metadata:
- Source file: tuning-and-testing.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 調校與測試

測試車輛介面的工具、該繪製哪些曲線，以及車子沒有回應時該檢查什麼。從第一次 PWM 量測到調校完成的速度控制器，操作程序請依照[車輛致動與速度控制](../../tutorial/09-drive-the-vehicle.md)進行。

## 測試工具

!!! danger "會驅動馬達的工具"

    同一時間只能執行一支驅動馬達的程式，並在使用標示為「直接」的工具之前停止 `just launch`。必須有第二個人拿著遙控器。

| 工具 | 驅動馬達 | 作用 |
|---|---|---|
| `just control basic vehicle_id:=car_b` | 收到命令時 | 啟動車輛介面與 ZED 相機的 IMU，不含 Autoware |
| `just tool controller` | 收到命令時 | 發佈速度、輪胎角度與檔位的鍵盤視窗 |
| `just control straight` | 是 | 以 0.8 m/s 重播約 10 m 的直線，然後停止 |
| `just control circle` | 是 | 以 0.6 m/s 與 15° 輪胎角度重播約一圈，然後停止 |
| [`scripts/control/keyboard_pwm_control.py`]([[ autosdv_src ]]/scripts/control/keyboard_pwm_control.py) | 直接 | 用鍵盤設定原始的馬達與轉向 PWM，不需要 ROS |
| [`scripts/testing/speed_control/run_trial.sh`]([[ autosdv_src ]]/scripts/testing/speed_control/run_trial.sh) | 直接 | 執行有防護的速度步階測試並記錄 |
| `just waypoint steer-hold` | 是 | 車子緩慢行駛時，把轉向保持在固定的偏移量 |
| `just waypoint steer-fit` | 否 | 由量測到的圓計算轉向比例 |
| `just calibration vehicle car_b` | 收到命令時 | 啟動不含規劃器的車輛堆疊，供速度步階使用 |
| `just calibration speed-steps` | 執行 `just waypoint engage` 之後 | 經由正常的命令路徑下達速度步階（0、0.3、0.6、0 m/s） |
| `just calibration record` | 否 | 把馬達擬合所需的資料錄到 `rosbags/calibration_<time>` |
| `just calibration fit-motor` | 否 | 由該錄製檔擬合馬達的死區、增益與時間常數 |
| [`scripts/testing/speed_control/hall_edges.py`]([[ autosdv_src ]]/scripts/testing/speed_control/hall_edges.py) | 否 | 計算霍爾感測器的邊緣數並量測其寬度 |
| [`scripts/control/gpio_read.py`]([[ autosdv_src ]]/scripts/control/gpio_read.py) | 否 | 即時顯示霍爾感測器腳位的電位與邊緣 |
| [`scripts/control/gpio_speed.py`]([[ autosdv_src ]]/scripts/control/gpio_speed.py) | 否 | 不需要 ROS 即可顯示輪速 |
| `just tool plotjuggler` | 否 | 啟動 PlotJuggler，用於即時主題與 CSV 檔案 |
| `just tool preflight` | 否 | 檢查執行中的堆疊，並指出是什麼讓它無法接合自動駕駛或移動 |
| `just tool tui` | 收到命令時 | 終端機監控程式，可顯示姿態與速度、設定路線並接合自動駕駛 |

### 單獨執行車輛介面

`just control basic` 載入的參數檔與完整堆疊相同，包括該車的 `speed_controller.param.yaml`。它沒有 `vehicle_cmd_gate`，也沒有規劃，所以[速度限制](./overview.md#速度限制)不適用。

### 鍵盤視窗

`just tool controller` 需要顯示器。點一下視窗讓它取得焦點。

| 按鍵 | 作用 |
|---|---|
| Up、Down | 目標速度，每次 0.1 m/s，最高 1.0 m/s |
| Left、Right | 輪胎角度，每次 1°，最大 22.5° |
| Enter | 轉向置中 |
| Space | 目標速度為 0 |
| `x`、`c`、`v` | 檔位 DRIVE、REVERSE、PARK |
| `z` | 閘門模式 AUTO 或 EXTERNAL |

步進量與上限位於 [`src/vehicle/control_test/config/keyboard_control.yaml`]([[ autosdv_src ]]/src/vehicle/control_test/config/keyboard_control.yaml)。目標速度 **在你放開按鍵後仍會保持**：請按 Space 停止。這個視窗有兩種輸出預設：

| 預設 | 發佈到 | 搭配使用 |
|---|---|---|
| External (Standard)，預設值 | `/external/selected/control_cmd` 與 `gear_cmd` | 完整堆疊；按 `z` 切換到 EXTERNAL |
| Direct (Bypass) | `/control/command/control_cmd` 與 `gear_cmd` | `just control basic` |

### 軌跡重播

`just control straight` 與 `just control circle` 會發佈 [`src/vehicle/control_test/trajectories/`]([[ autosdv_src ]]/src/vehicle/control_test/trajectories) 中依時間排定的曲線。請先啟動 `just control basic`。重播沒有距離、超速或失速的防護，唯一的限制就是曲線自己的速度。結束時會印出速度誤差的均方值。

### 原始 PWM 鍵盤工具

`keyboard_pwm_control.py --vehicle-id car_b` 會從該車的 `actuator.param.yaml` 讀取空檔、極限與中心。`--stop`、`--motor-max` 與 `--centre` 等選項可在單次執行中覆寫它們，`--motor-step` 則設定每次按鍵的計數。它不會套用致動器的任何安全停車。

### 速度步階測試

`run_trial.sh <vehicle_id> <name>` 只執行 `velocity_report` 與致動器，發佈一段速度曲線，並在超速、失速、超出距離、失去速度回報或超過執行時間時中止。它會寫入 `tmp/speed_control/<vehicle_id>/<name>.csv`，並印出每個步階的穩態誤差、標準差、上升時間與峰值。

- `--` 之前的引數是致動器參數，例如 `-p kp_speed:=8.0`。
- `--` 之後的引數會交給 `step_test.py`，例如 `--profile 0:1,0.3:2,0:2`。
- `-p dry_run:=true` 不會寫出 PWM。

各項防護及其預設值在[步階測試](../../tutorial/09-drive-the-vehicle.md#步階測試)。

## 繪圖主題

| 曲線 | 主題 |
|---|---|
| 目標速度 | `/control/command/control_cmd/longitudinal/velocity` |
| 量測速度 | `/vehicle/status/velocity_status/longitudinal_velocity` |
| 命令的輪胎角度 | `/control/command/control_cmd/lateral/steering_tire_angle` |
| 馬達與轉向 PWM | `/autosdv/actuator_node/debug/pwm_values/data[0]`、`data[1]` |
| P、I 與 D 項 | `/autosdv/actuator_node/debug/pid_values/data[4]`、`data[5]`、`data[6]` |

與 `pwm_values` 並列的 `mode` 和 `esc_state` 是文字：請用 `ros2 topic echo` 讀取。如何由曲線決定參數的調整，參閱[響應曲線](../../tutorial/09-drive-the-vehicle.md#響應曲線)。

錄製相同的訊號：

```bash
ros2 bag record -o tmp/control_test \
  /control/command/control_cmd /vehicle/status/velocity_status \
  /autosdv/actuator_node/debug/pwm_values /autosdv/actuator_node/debug/pid_values \
  /autosdv/actuator_node/debug/mode /autosdv/actuator_node/debug/esc_state
```

## 疑難排解

從致動器的模式開始，它說明馬達為什麼得到目前的 PWM：

```bash
ros2 topic echo --qos-durability transient_local /autosdv/actuator_node/debug/mode
```

### 馬達沒有回應

| 觀察 | 原因或處理方式 |
|---|---|
| 致動器在啟動時就結束 | 讀它的訊息：它會指出缺少 `vehicle_id` 或被拒絕的參數 |
| 日誌顯示 `Failed to initialize PCA9685` | 用 `sudo i2cdetect -y 7` 檢查板子，並檢查 `i2c` 群組與[配線](../../reference/hardware/wiring-diagrams.md#pca9685-pwm-驅動器) |
| 模式為 `waiting` | 尚未收到控制命令或速度回報 |
| 模式為 `override_neutral:command_timeout` | 命令來源停止了，或它的時間戳記過時；日誌會說明是哪一種 |
| 模式為 `override_neutral:emergency` | Autoware 要求停車；參閱[最小風險操作](../mrm.md) |
| 模式為 `override_neutral:wheel_speed` | 馬達受到驅動卻沒有輪速；檢查感測器，見下文 |
| 模式為 `active`，PWM 有變化，但沒有動作 | 切換開關在遙控器那一側、動力電池未開啟，或 PWM 低於 `forward_start_pwm` |
| 完整堆疊：車子無法接合自動駕駛 | `just tool preflight` |

### 輪速為零

1. 在地面上推動車子，不要放在支架上，並觀察模組的 LED。如果它一直不亮，請檢查 5 V 供電與磁鐵的間隙。
2. 如果 LED 會閃爍，執行 `hall_edges.py`。如果它什麼都沒計到，表示訊號沒有到達腳位 16。
3. 如果它每公尺計到約 36 個上升緣，請檢查 `velocity_report_node` 是否在執行，以及 `velocity_report.yaml` 中的 `pin` 是否相符。

執行 `hall_edges.py`、`gpio_read.py` 或 `gpio_speed.py` 之前，請先停止車輛介面：只有一支程式能佔用該腳位。

### 速度振盪

| 觀察 | 原因或處理方式 |
|---|---|
| 低速時前衝、滑行、再前衝 | ESC 的死區；參閱 [ESC 死區補償](./control-details.md#esc-死區補償) |
| 在目標附近持續擺盪 | 降低 `kp_speed` 或 `ki_speed` |
| 只有量測速度出現尖峰 | 感測器鬆動，或磁鐵間距不均 |

### 轉向故障

| 觀察 | 原因或處理方式 |
|---|---|
| Left 讓車子右轉 | `tire_angle_to_steer_ratio` 的正負號 |
| 任何命令都會打到底 | 載入的是預設比例；[請量測該車的比例](../../tutorial/09-drive-the-vehicle.md#步驟-3轉向校正) |
| 小的命令沒有作用 | 伺服的死區；設定 `steer_deadband` |
| 車子偏向一側 | `init_steer` 偏離了中心 |
| 抖動，或對 PWM 變化沒有回應 | 來自 ESC 的伺服 6 V 供電，或連桿卡住 |

## 相關頁面

- [控制細節](./control-details.md)：每個參數與除錯主題
- [硬體細節](./hardware.md)：各車的量測值
- [指令參考](../../reference/commands.md)：所有 recipe
