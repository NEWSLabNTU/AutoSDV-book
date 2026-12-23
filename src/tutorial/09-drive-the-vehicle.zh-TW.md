<!--
Translation Metadata:
- Source file: 09-drive-the-vehicle.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 9. 車輛致動與速度控制

在任何東西自行駕駛這台車之前，先讓它變得可以駕駛。你會檢查輪速感測器、量測馬達的 PWM 點與轉向伺服的中心和兩端、把它們寫入該車自己的參數檔、透過車輛介面手動駕駛，並調校後續每一章都仰賴的速度控制器。

| | |
|---|---|
| **你將會** | 檢查霍爾感測器、量測 ESC 的 PWM 點與死區、校正轉向、填寫該車的 `individual_params` 檔案、用鍵盤手動駕駛、對 `AckermannSpeedPID` 做步階測試並調校 |
| **你需要** | 一台感測器已能啟動的 AutoSDV 車輛；一個能抬起後輪的支架；約 5 m 淨空的平坦地面；捲尺與粉筆；一支遙控器與一個拿著它的人 |
| **時間** | 一個時段用於量測；之後則是電池允許多少次步階測試就做多少次 |
| **先備內容** | [7. ROS 2](07-ros2-instrumenting-a-drive.md)、[8. 感測器啟動](08-bring-up-sensors.md)、[在車上執行](../running/on-the-vehicle.md) |

## 命令路徑

Autoware 的控制器終止於一個主題 `/control/command/control_cmd`：一個目標速度與一個輪胎角度。在它之下的一切都是 AutoSDV 的車輛介面，位於 `autosdv_vehicle_interface`，而這正是本章要校正的對象。

![命令如何到達車輪：control_cmd 到 actuator_node，經由 I2C 到 PCA9685，通道 0 接 ESC 與馬達，通道 1 接轉向伺服；KY-003 霍爾感測器供應 velocity_report_node，其速度送往致動器與 Autoware；steering_status_node 則回傳命令值](../figures/diagrams/command-path.webp)

- **馬達是開迴路硬體。** ESC 接受的是 PWM 計數，而不是速度。迴路由致動器自己閉合：它的速度控制器每秒 100 次，把目標速度與霍爾感測器的速度轉換成一個計數。
- **轉向是完全的開迴路。** 車上沒有轉向角感測器。致動器把輪胎角度換算成伺服計數，`pwm = init_steer + int(average_angle * tire_angle_to_steer_ratio)`，並限制在 `min_steer..max_steer` 之內，而 `steering_status` 會把 **命令** 當作量測值重新發佈。因此不論對錯，Autoware 的控制器看到的永遠正是它所要求的角度。
- **致動器會自行停車**：當命令中斷 0.3 s（`control_cmd_timeout`）或速度回報中斷 0.5 s（`velocity_timeout`）時，它會先煞車，再回到空檔，轉向置中。

預設值位於 [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_interface/params/actuator.yaml`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/blob/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_interface/params/actuator.yaml)。各實體車之間的差異則存放在 Autoware 的實例層 `src/param/autoware_individual_params/individual_params/config/<vehicle_id>/autosdv_vehicle/`，它在預設值之後載入，所以以該車的值為準：

| 檔案 | 內容 |
|---|---|
| `actuator.param.yaml` | ESC 的 PWM 點、伺服的中心與兩端、轉向比例與死區 |
| `speed_controller.param.yaml` | 該車對 `AckermannSpeedPID` 的調校：增益、`esc_deadzone_compensation`、`drive_floor_pwm` |

隨附的實例有 `car_a`、`car_b`、`car_c` 與 `sim`（模擬的標稱車，絕不是實體車）。每個會駕駛車輛的啟動都要帶 `vehicle_id:=<car>`，而且沒有預設值：各車停止的計數不同（A 380、B 390、C 385），用錯檔案會讓車子開動而不是停下。

!!! danger "馬達轉動之前"
    - 每次通電測試都要有第二個人拿著 **遙控器**，並能立刻切斷油門。
    - 量測 PWM 時 **後輪必須離地**，車子放在支架上，手遠離車輪。
    - **絕對不要下達低於空檔超過 10 個計數的命令。** 再往下，ESC 會備妥倒車，而下一個偏低的命令就會讓車子倒退。
    - 同一時間只能有一支程式驅動馬達。使用本章的任何工具之前，先停止 `just launch`：否則堆疊自己的致動器與 `vehicle_cmd_gate` 會和它互相搶奪控制。

## 步驟 1：輪速感測器檢查

速度控制器的表現不可能好過 `/vehicle/status/velocity_status`。KY-003 對直徑 10.5 cm 的後輪上的 12 顆磁鐵計時（`params/velocity_report.yaml`），大約是每公尺 36 個脈衝。先在沒有任何東西驅動馬達的情況下單獨檢查它：

```bash
cd ~/AutoSDV
python3 scripts/testing/speed_control/hall_edges.py 45    # 然後在地面上推動車子
```

預期上升緣與下降緣的計數相符，每推動一公尺大約有 36 個上升緣。請 **在地面上** 進行：在支架上，懸吊會讓車輪下垂而遠離感測器，於是它什麼都讀不到。如果模組的 LED 會閃爍，但腳位一直停在 LOW，表示訊號沒有到達 Jetson；請檢查到 BOARD 腳位 16 的配線。

## 步驟 2：ESC 的 PWM 點

ESC 不是線性放大器。從靜止開始，在命令到達 **前進啟動** 點之前，它什麼都不做；一旦開始移動，它會持續驅動，直到降至較低的 **前進維持** 點；低於空檔附近的靜止區間時，它會 **煞車**；而只有在遠低於空檔處先做一次備妥動作之後，它才會倒車。停止就是讓計數落在什麼都不會動的那個區間內。

![模擬車的 PWM 數線](../figures/labs/lab2/pwm-line.webp)

*模擬車（`sim`）的 PWM 數線：空檔 370，靜止區間 365-375，從靜止開始的前進啟動 376，移動中的前進維持 375，更低則煞車。真實車輛有相同的標記，但位於它自己的計數：car C 在 380 到 390 之間靜止，在 400 啟動，並在高於 390 時維持。*

把車放在支架上，停止堆疊，直接驅動 PCA9685：

```bash
python3 scripts/control/keyboard_pwm_control.py --vehicle-id car_c --motor-step 1
#   w / s：馬達加 / 減一個計數            q：停止（先煞車，再空檔）
#   a / d：轉向加 / 減                    e：轉向置中       h：說明
```

它會從該車的 `individual_params` 讀取空檔與極限並印出來。記下它起始的空檔 $n$，然後：

1. 每次按 `w` 增加一個計數，間隔約 2 s，直到車輪開始轉動：這是 **前進啟動**（`forward_start_pwm`）。
2. 再增加約 10 個計數，然後每次按 `s` 減少一個計數，直到車輪不再受驅動而開始滑行：這是 **前進維持**（`forward_hold_pwm`），也就是移動中的車子會滑行的最高計數。
3. 車輪在約 $n + 15$ 轉動時，降到 $n - 3$，再來是 $n - 5$，再來是 $n - 8$，每次嘗試之間都回到 $n + 15$。低於煞車點時車輪會急停；在煞車點及以上則會滑行。請保持在空檔的 10 個計數以內。
4. 檢查空檔本身：從靜止開始，在 $n$ 時沒有東西會動。如果車輪緩慢轉動，表示 $n$ 在靜止區間之外；請用 `--stop` 嘗試另一個值，它只在這次執行中覆寫檔案的空檔值。

死區是從前進維持到前進啟動之間的間隔：在這些計數下，停著的車保持停止，移動中的車保持移動。在 car C 上是 391-399。在地面上，車子需要的計數比在支架上多幾個，這就是步驟 6 要在地面上調校的原因。

倒車門檻（`reverse_stop_pwm`、`reverse_start_pwm`、`reverse_arm_pwm`）需要用到本章禁止的備妥動作；car A、B 與 C 已經有這些值。對新車請讓它們保持為 0（未量測）。設定之後，致動器會拒絕 `brake_pwm` 可能備妥倒車的設定，而且絕不會在未被要求時讓車子倒退。

## 步驟 3：轉向校正

車子仍在支架上，用 `keyboard_pwm_control.py` 逐車量測伺服。以下是各車之間不同的值，也是你唯一要設定的值：

| 值 | 量測方式 | 鍵 |
|---|---|---|
| 中心 | 前輪指向正前方時的計數（`e` 會回到它） | `init_steer` |
| 兩端 | 逐步按 `a` 與 `d`，直到車輪不再繼續轉：即兩側的極限位置 | `min_steer`、`max_steer` |
| 方向 | **較高** 的計數讓車子右轉還是左轉 | `tire_angle_to_steer_ratio` 的正負號 |
| 死區 | 中心附近車輪不會動的計數範圍（如果有的話；car C 約 13） | `steer_deadband` |

**各車的方向不同**，而已知的「轉向相反」問題就是這個正負號。Autoware 的輪胎角度以 **左** 為正。在 car A 與 B 上，較高的計數會右轉，所以它們的比例為負；在 car C 上，較高的計數會左轉，所以它的比例為正。工具自己的 `a`/`d` 標示假設了某一個方向，所以請相信車輪，而不是標示。

**比例需要在地面上繞圈來量測。** `actuator.yaml` 的預設值 -1000 計數/rad 疑似大了好幾倍：在 50 個計數的範圍下，它在 0.05 rad（約 3°）就到達極限位置，所以每個更大的命令都是打到底。請改用量測的：

1. 在地面上，把轉向保持在偏離中心 $k$ 個計數的位置（`a`/`d`），緩慢開完一整圈（`w` 剛超過前進啟動），並在每四分之一圈用粉筆標記後軸的中心。
2. 量測後軸處的圓半徑 $R$，並在另一側重複一次。
3. 致動器是把比例乘上 Ackermann 的 **平均** 車輪角度。以軸距 $L = 0.319$ m、輪距 $T = 0.263$ m：

$$
\bar\delta = \tfrac{1}{2}\left(\arctan\frac{L}{R - T/2} + \arctan\frac{L}{R + T/2}\right),
\qquad
\text{ratio} = \pm\frac{k}{\bar\delta}
$$

正負號取自上表的方向一列。以 car A 為例，它在 95 個計數時繞出 $R = 0.815$ m：$\bar\delta = 0.381$ rad，比例為 $-249$。

**不要更動** [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/vehicle_info.param.yaml`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/blob/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/vehicle_info.param.yaml) 中的幾何：`wheel_base`、`wheel_tread` 與 `max_steer_angle`（0.349 rad）由所有車輛共用，也是規劃器決定每條軌跡尺寸時的依據。致動器會從那裡讀取它們；不要把它們複製到各車的檔案中。

## 步驟 4：各車參數檔

把你量測到的值放進該車的 `actuator.param.yaml`。以下是 car C 的，經過節錄：

```yaml
# individual_params/config/car_c/autosdv_vehicle/actuator.param.yaml
/**:
  ros__parameters:
    init_pwm: 385            # 空檔，靜止區間 380..390 的中間
    brake_pwm: 375           # 停車用的煞車：在空檔的 10 個計數以內
    forward_start_pwm: 400
    forward_hold_pwm: 390
    reverse_stop_pwm: 380
    reverse_start_pwm: 375
    reverse_arm_pwm: 340
    init_steer: 400
    min_steer: 320
    max_steer: 480
    steer_deadband: 13
    tire_angle_to_steer_ratio: 132.0   # 暫定：尚未在 car C 上量測
```

在每個值旁邊寫上註解，說明它是何時、如何量測的；隨附的檔案就是這樣做的，而下一個人也是靠這個知道哪些數字可以信任。沒有量測的值不要寫進檔案（ESC 門檻則保持為 0），這樣就會套用預設值，也不會有人誤以為它是量測值。

若是 **新車**，請複製一個既有的實例目錄，例如從 `config/car_c` 複製到 `config/car_d`，替換其中的值，並執行 `just build`，讓新檔案被安裝。編輯既有檔案不需要重新建置（工作空間是以 `--symlink-install` 建置的），只需重新啟動讀取它的程式。

## 步驟 5：手動駕駛

現在改為透過車輛介面駕駛，而不是繞過它。把車放在前方有空間的地面上，手持遙控器，並單獨啟動車輛介面，不啟動 Autoware：

```bash
just control basic vehicle_id:=car_c     # 終端機 1：致動器、velocity_report、檔位管理器、提供 IMU 的 ZED
just tool controller                     # 終端機 2：鍵盤視窗（需要顯示器）
```

在控制器視窗中，選擇 **Direct (Bypass)** 輸出預設，它會自行發佈到 `/control/command/control_cmd`；點一下視窗讓它取得焦點，按 `x` 進入 DRIVE，然後駕駛：

| 按鍵 | 作用 |
|---|---|
| Up / Down | 目標速度增加／減少 0.1 m/s（最高 1.0 m/s） |
| Left / Right | 輪胎角度向左／向右 1° |
| Enter | 轉向置中 |
| Space | 停止（目標為 0） |

步進量與上限來自 [`src/vehicle/control_test/config/keyboard_control.yaml`]([[ autosdv_src ]]/src/vehicle/control_test/config/keyboard_control.yaml)。檢查三件事：

- **Left 會左轉。** 如果 Left 讓車子右轉，表示 `tire_angle_to_steer_ratio` 的正負號錯了（步驟 3）。
- **Enter 會直行。** 如果不會，表示 `init_steer` 偏離了中心。
- **Space 會停下車子**，而且不會向後滑：速度高於 `brake_threshold`（0.2 m/s）時煞車，之後回到空檔。

`just control basic` 載入的檔案與完整堆疊相同：`actuator.yaml`、該車的 `actuator.param.yaml`，然後是它的 `speed_controller.param.yaml`。調校檔仍是空白的車會以預設增益執行，沒有死區補償，在 0.1-0.3 m/s 時可能會突然前衝再滑行；那是步驟 6 要修正的，不是這一步的錯誤。

??? note "`just control straight` 指令"
    在 `just control basic` 執行時，它會以開迴路重播 `straight_10m.yaml`：在 2 s 內加速到 0.8 m/s，全程約 10 m，最後保持停止。它沒有距離、超速或失速的防護，所以請手持遙控器，並留出超過 10 m 的淨空。步驟 6 改用有防護的步階測試。

## 步驟 6：速度控制器調校

車輛的預設速度控制器是 `AckermannSpeedPID`。在它的主動模式下，令 $e = v^* - v$：

$$
\mathrm{PWM} = n + \mathrm{clip}_{\pm m}\left(K_p e + K_i \int e\,dt - K_d \dot v\right)
$$

其中 $n$ 是該車的空檔，$m$ 是其 PWM 範圍的一半。它沒有前饋：命令從空檔開始，必須由積分項帶著它穿過死區。包在它外面的外殼負責停車：目標接近零時，只要速度高於 `brake_threshold` 就煞車（`brake_pwm`），一旦速度低於 `full_stop_threshold`（0.1 m/s）就保持空檔。

**死區的補償。** 若沒有輔助，PID 會靠積分器爬過死區，車子在越過前進啟動時突然前衝，PID 退回到前進維持或更低，ESC 放開，車子滑行，然後不斷重複：這是一種黏滑循環，重新調校只會讓它變得更快。`esc_deadzone_compensation` 能打破它。對於正的目標，PID 的零點會移到剛好高於前進維持的位置，讓 ESC 持續驅動，而從靜止開始時，命令會從前進啟動開始。當滾動摩擦需要更多時，`drive_floor_pwm` 會提高這個下限；它必須介於 `forward_hold_pwm` 與 `forward_start_pwm` 之間。這項補償 **需要兩者都已量測**（步驟 2）：如果開啟它而缺少 `forward_hold_pwm`，致動器會拒絕啟動。

### 步階測試

這項測試只執行 `velocity_report` 與致動器，載入方式與堆疊相同（`actuator.yaml`、車輛幾何、該車的 `actuator.param.yaml`，然後是它的 `speed_controller.param.yaml`），並代替 Autoware 把一段速度曲線發佈到 `/control/command/control_cmd`。先停止堆疊，把車放在前方有 3 m 淨空的地面上，手持遙控器：

```bash
scripts/testing/speed_control/run_trial.sh car_c base                     # 該車目前的調校
scripts/testing/speed_control/run_trial.sh car_c kp8 -p kp_speed:=8.0 -p ki_speed:=4.0
```

`--` 之前的引數是致動器參數的覆寫，所以你不必編輯檔案就能嘗試某個設定；`--` 之後的則交給 `step_test.py`（`--help` 會列出它們）。預設的速度曲線是停止 2 s、以 0.3 m/s 行駛 3 s、以 0.5 m/s 行駛 3 s、停止 3 s。它的防護如下：

| 防護 | 預設 |
|---|---|
| 馬達 PWM 上限 | `forward_start_pwm + 10`；`MAX_PWM=` 最多可提高到 `+ 25` |
| 距離 | 在 3 m 中的 2.7 m 處中止（`--max-distance`、`--stop-margin`） |
| 超速 | 連續 3 次回報高於 1.0 m/s（`--overspeed`） |
| 失速 | PWM 在 `forward_start_pwm + 3` 或更高，且 1.5 s 沒有速度 |
| 失去速度訊號 | 0.5 s 沒有回報 |
| 執行時間 | 20 s；整個測試在 30 s 時會被強制終止 |

它會拒絕沒有量測 `forward_start_pwm` 的車。若要以更接近後續章節行駛速度的條件測試，請像規劃器那樣以斜坡加速，並允許更多的空間與 PWM（以下為 car C 的數值）：

```bash
MAX_PWM=415 scripts/testing/speed_control/run_trial.sh car_c ramp08 -- \
    --profile 0:1,0.8:4,0:3 --ramp 0.5 --max-distance 5.0
```

### 響應曲線

`step_test.py` 會為每個步階印出一行：穩態平均值與誤差、標準差、上升時間、峰值，以及該步階最後兩秒的 PWM 範圍。每 20 ms 的取樣都會寫入 `tmp/speed_control/<car>/<name>.csv`：目標、速度、PWM、P、I 與 D 項、致動器的模式與 ESC 狀態。用 `just tool plotjuggler` 開啟它（載入 CSV，以 `t` 作為時間軸），或用 PlotJuggler 的 ROS 2 主題訂閱功能即時觀察：

| 曲線 | 主題 |
|---|---|
| 目標速度 | `/control/command/control_cmd/longitudinal/velocity` |
| 量測速度 | `/vehicle/status/velocity_status/longitudinal_velocity` |
| 馬達 PWM（`data[1]` 是轉向） | `/autosdv/actuator_node/debug/pwm_values/data[0]` |
| P、I、D 項 | `/autosdv/actuator_node/debug/pid_values/data[4]`、`[5]`、`[6]` |
| 模式、ESC 狀態 | `/autosdv/actuator_node/debug/mode`、`/autosdv/actuator_node/debug/esc_state` |

一次只改一項設定，而且每次只改一點：

| 速度曲線顯示 | 調整 |
|---|---|
| 一開始要等很久車子才會動 | 提高 `ki_speed`，或開啟 `esc_deadzone_compensation` |
| 起步時突然前衝，接著滑行，不斷重複 | `esc_deadzone_compensation: true`；檢查 `drive_floor_pwm` |
| 速度在目標附近振盪 | 降低 `kp_speed` |
| 速度穩定在略低於目標處 | 提高 `ki_speed`；如果 I 項停在它的極限，則提高 `integral_limit` |
| 起步或負載改變後出現過衝 | 降低 `ki_speed` 或 `integral_limit` |
| 馬達在行駛途中停止，紀錄顯示沒有輪速 | 是霍爾感測器的問題（步驟 1），不是增益 |

隨著電池放電，同一速度所需的 PWM 會漂移，所以固定的對應表無法取代積分器；在宣告完成之前，請分別以剛充飽與電量偏低的電池重新執行 `base`。

### 調校結果儲存

把調校結果寫入該車自己的檔案。以下是 car C 的，以這些測試量測得出：

```yaml
# individual_params/config/car_c/autosdv_vehicle/speed_controller.param.yaml
/**:
  ros__parameters:
    kp_speed: 12.0
    ki_speed: 6.0
    esc_deadzone_compensation: true
    drive_floor_pwm: 397      # 介於 forward_hold_pwm (390) .. forward_start_pwm (400) 之間
```

空的檔案（`ros__parameters: {}`，car A 與 B 隨附的就是如此）表示採用 `actuator.yaml` 中的預設值：`kp_speed` 12.0、`ki_speed` 10.0、`kd_speed` 0.001、`integral_limit` 50、`enable_conditional_integration` true、`derivative_filter_alpha` 0.15，沒有補償。

## 步驟 7：完整堆疊驗證

`just launch` 透過 `autosdv_vehicle_launch/launch/vehicle_interface.launch.xml` 啟動車輛介面，它會以和步階測試相同的順序載入該車的兩個檔案。在執行中的堆疊上確認：

```bash
just launch vehicle_id:=car_c                              # 終端機 1
ros2 param get /autosdv/actuator_node kp_speed             # 終端機 2：你的值
ros2 param get /autosdv/actuator_node esc_deadzone_compensation
```

從這裡開始，堆疊的速限也會生效：`autosdv_speed_limit` 會發佈 3 km/h（0.83 m/s）的預設速限。請用 `run_trial.sh` 的 `-p` 覆寫來嘗試設定；`just launch` 只會讀取該車的檔案，並忽略 `speed_controller_params:=`。

## 疑難排解

| 症狀 | 原因或處理方式 |
|---|---|
| `hall_edges.py` 什麼都沒計到 | 車子在支架上（車輪下垂而遠離感測器），或訊號沒有到達腳位 16 |
| 致動器拒絕啟動，並提到 `vehicle_id` | 在車上的每次啟動都需要 `vehicle_id:=car_x`；沒有預設值 |
| 致動器拒絕該組設定，並提到 `brake_pwm` 或 `init_pwm` | 設定了倒車門檻時，煞車必須保持高於 `reverse_arm_pwm`，空檔則必須在 `reverse_stop_pwm..forward_start_pwm - 1` 之內 |
| 致動器拒絕 `esc_deadzone_compensation` | `forward_hold_pwm` 沒有量測，或 `drive_floor_pwm` 在死區之外 |
| 車子在空檔時緩慢移動 | `init_pwm` 在靜止區間之外；重新量測（步驟 2） |
| 停車後車子處於倒車備妥狀態，下次起步會倒退 | 煞車低於空檔太多；提高 `brake_pwm` |
| 馬達在 1 s 後停止，並且在收到停止命令之前都不再轉動 | 輪速檢查：以高於前進啟動 10 個計數驅動，卻沒有速度回報。請修正感測器；若是刻意抬起車輪測試，執行 `ros2 param set /autosdv/actuator_node wheel_speed_check_enabled false` |
| Left 讓車子右轉 | `tire_angle_to_steer_ratio` 的正負號 |
| 任何轉向命令都會打到底 | 比例太大（預設的 -1000）；請量測它（步驟 3） |
| 車子在低速時前衝、滑行、再前衝 | ESC 的死區：`esc_deadzone_compensation: true` 與量測過的 `drive_floor_pwm` |
| 編輯參數沒有效果 | 節點沒有重新啟動、你編輯了另一台車的檔案，或新檔案沒有安裝（`just build`） |
| `run_trial.sh` 說已有致動器在執行 | 先停止 `just launch` 或 `just control basic` |
| 之後在完整堆疊上，車子無法接合自動駕駛或不會移動 | `just tool preflight` 會指出第一個未通過的檢查 |

## 成果

一台馬達、轉向與輪速感測器都已量測的車，量測值連同日期記錄在它自己的 `individual_params` 檔案中；它已透過 Autoware 所使用的同一個車輛介面手動駕駛過；還有一個在地面上調校好的速度控制器，並有曲線說明理由。之後每一章都透過它駕駛。接下來，[10. LiDAR 與相機校正](10-lidar-camera-calibration.md)會為這台車上的感測器定出姿態。
