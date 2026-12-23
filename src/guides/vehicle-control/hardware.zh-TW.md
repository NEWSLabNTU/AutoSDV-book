<!--
Translation Metadata:
- Source file: hardware.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 硬體細節

致動器與輪速感測器的電氣與 PWM 特性。零件：[核心組件](../../reference/hardware/core-components.md)；連接：[配線圖](../../reference/hardware/wiring-diagrams.md)；安裝：[車輛組裝](../../getting-started/hardware-assembly.md)。

## PCA9685 PWM 驅動器

| 屬性 | 值 | `actuator.yaml` 中的參數 |
|---|---|---|
| I2C 位址 | 0x40 | `i2c_address`（64） |
| I2C 匯流排 | 7，在 AGX Orin 上是 `/dev/i2c-7` | `i2c_busnum` |
| PWM 頻率 | 60 Hz，週期 16.67 ms | `pwm_freq` |
| 解析度 | 12 位元，每週期 4096 個計數 | |
| 通道 0 | 馬達 ESC | |
| 通道 1 | 轉向伺服 | |

本手冊中的每個 PWM 值都是 4096 中的計數；一個計數約為 4.07 μs，所以 370 是 1.51 ms 的脈衝。

**這塊板子會保持最後的脈衝。** 如果軟體沒有寫入空檔就終止，ESC 與伺服會持續收到最後的命令。

以下指令印出 `40` 時，表示板子有回應：

```bash
sudo i2cdetect -y 7
```

執行堆疊的使用者必須在 `i2c` 群組中：

```bash
sudo usermod -a -G i2c $USER    # 然後登出再登入
```

## 馬達 ESC

ESC 接受的是 PWM 計數而非速度，而且不是線性的：

- **前進有遲滯。** 停著的車需要 `forward_start_pwm` 才會起步；移動中的車會持續受驅動直到降至 `forward_hold_pwm`。兩者的間隔就是死區。
- **空檔是一個區間**：在 `init_pwm` 附近車子不會動。
- **低於該區間時 ESC 會煞車**，不會倒車。
- **倒車必須先備妥**：拉到 `reverse_arm_pwm` 或更低，再回到空檔附近。備妥之後，車子在 `reverse_start_pwm` 開始後退、在 `reverse_stop_pwm` 停止；到達 `forward_start_pwm` 的命令會解除備妥。

因此停車用的煞車必須保持高於 `reverse_arm_pwm`，否則每次停車都會備妥倒車。

| 參數 | `car_a` | `car_b` | `car_c` | `sim` |
|---|---|---|---|---|
| `init_pwm`（空檔，即停止） | 380 | 390 | 385 | 370 |
| `brake_pwm` | 360 | 365 | 375 | 340 |
| `forward_start_pwm` | 385 | 395 | 400 | 376 |
| `forward_hold_pwm` | 未量測 | 未量測 | 390 | 375 |
| `reverse_stop_pwm` | 375 | 385 | 380 | 365 |
| `reverse_start_pwm` | 365 | 380 | 375 | 355 |
| `reverse_arm_pwm` | 345 | 355 | 340 | 335 |

- 實體車以 5 個計數為一步量測。它們的 `brake_pwm` 是暫定值：煞車而不備妥倒車尚未經過測試。
- 馬達的限幅範圍 `min_pwm` 360 到 `max_pwm` 470，每台車都相同。
- 同一速度所需的 PWM 隨電池電量、負載與地面而變，所以沒有 PWM 對速度對照表；致動器以輪速[閉合迴路](./control-details.md#速度控制器)。

以各車的 [`actuator.param.yaml`](./overview.md#各車檔案) 為準。狀態機與量測：[`esc-pwm-model.md`]([[ autosdv_src ]]/docs/design/esc-pwm-model.md)。要量測一台車，請依照 [ESC 的 PWM 點](../../tutorial/09-drive-the-vehicle.md#步驟-2esc-的-pwm-點)進行。

## 轉向伺服

| 參數 | `car_a` | `car_b` | `car_c` | `sim` |
|---|---|---|---|---|
| `init_steer`（直行） | 489 | 400 | 400 | 489 |
| `min_steer` 到 `max_steer` | 394 到 584 | 330 到 470 | 320 到 480 | 439 到 539 |
| `tire_angle_to_steer_ratio`（計數/rad） | -249 | -166 | 132，未量測 | -1000，預設值 |
| `steer_deadband`（計數） | 0 | 0 | 13 | 0 |
| 較高的計數會轉向 | 右 | 右 | 左 | |

- **各車的方向不同。** Autoware 的輪胎角度以左為正，所以較高計數會右轉的車，比例為負。
- **不要在車上使用預設比例。** 在 -1000 計數/rad 與 50 計數的範圍下，每個大於 0.05 rad（約 3°）的命令都會打到底。參閱[已知設定缺陷第 8 項]([[ autosdv_src ]]/docs/known-config-defects.md)。
- **在 car C 上，車輪只在滾動時才會跟著伺服轉**，而且其伺服在中心附近有一段車輪不動的死區。
- 轉向極限（`max_steer_angle`，0.349 rad）、`wheel_base`（0.319 m）與 `wheel_tread`（0.263 m）為所有車輛共用，位於規劃器也會讀取的 `vehicle_info.param.yaml`。

要量測一台車，請依照[轉向校正](../../tutorial/09-drive-the-vehicle.md#步驟-3轉向校正)進行。

## 輪速感測器

一個 KY-003 霍爾效應模組，裝在其中一個後輪上。

| 屬性 | 值 | `velocity_report.yaml` 中的參數 |
|---|---|---|
| 訊號腳位 | 16，BOARD 編號 | `pin` |
| 車輪每轉的磁鐵數 | 12 | `markers_per_rotation` |
| 車輪直徑 | 10.5 cm | `wheel_diameter` |
| 每顆磁鐵的距離 | 2.75 cm，每公尺約 36 顆磁鐵 | |
| 輸出 | 磁鐵在感測器下方時為 LOW | `active_level`（0） |
| 與磁鐵的間隙 | 小於 5 mm | |
| 供電 | 5 V；感測器晶片的規格從 4.5 V 起 | |

- **它沒有方向**：回報的速度永遠不是負值。
- **它看不見緩慢移動**：低於約 0.055 m/s 時回報 0。
- **它會抖動**：每顆磁鐵讓輸出切換兩次，每次切換都是一串邊緣；節點對每顆磁鐵只計一串。
- **在支架上它什麼都讀不到**：抬起時懸吊讓車輪下垂而遠離感測器。請在地面上測試。
- 磁鐵經過時 LED 會亮；LED 閃爍但腳位一直停在 LOW，表示訊號沒有到達 Jetson。

從邊緣到速度：[速度估計](./control-details.md#速度估計)。

## 相關頁面

- [車輛控制總覽](./overview.md)：節點、主題與安全停車
- [控制細節](./control-details.md)：這些值如何使用
- [調校與測試](./tuning-and-testing.md)：測試各部分的工具
