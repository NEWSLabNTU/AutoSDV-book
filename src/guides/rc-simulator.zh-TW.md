<!--
Translation Metadata:
- Source file: rc-simulator.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# RC 模擬器

`just sim rc` 以車輛自己的車輛介面駕駛一台模擬車。Autoware 的規劃與控制和在車上時一樣，真實的致動器節點把它的命令轉換成 PWM 計數，而車輛的模型（ESC、馬達、電池、輪胎、霍爾感測器）則以輪速感測器的邊緣訊號與姿態回應。不需要車、感測器或 GPU。

![just sim rc 執行的內容](../figures/diagrams/rc-sim.webp)

## 模擬器比較

| 模擬器 | 指令 | 真實的部分 | 模擬或缺少的部分 |
|---|---|---|---|
| [路徑規劃模擬](../tutorial/02-planning-simulation.md) | `just coss planning-sim` | 規劃、控制 | 車輛是簡單的運動模型；沒有車輛介面 |
| **RC 模擬器** | `just sim rc` | 規劃、控制、車輛介面 | 車輛與它的馬達；沒有感測、定位或感知 |
| [記錄重播模擬](../tutorial/03-logging-simulation.md) | `just coss logging-sim` | 感測、定位、感知 | 錄製的行駛；沒有東西被駕駛 |

凡是介於 Autoware 的命令與車輪之間的事，都使用 RC 模擬器：速度控制器、ESC 的死區、煞車、在停止線上停車、致動器的安全行為。

## 用法

```bash
just sim rc
just sim rc rviz:=false
just sim rc map:=data/my_site      # 你自己的地圖目錄
```

在 RViz 中，於賽道終點設定 **2D Goal Pose**，然後啟用自動駕駛。初始姿態已為你設定好：是賽道的起點；在你自己的地圖上則是原點，朝向 +x。在封閉的迴圈上，於起點後方約 1 m 設定一個目標，就能行駛完整的一圈。`play_launch` 的網頁介面位於連接埠 8081；當電腦上的另一個堆疊已經使用它時，請設定 `RC_SIM_WEB_ADDR`（例如 `127.0.0.1:8092`）。

## 啟動參數

| 參數 | 預設值 | 意義 |
|---|---|---|
| `map:=DIR` 或 `track:=DIR` | 一段 131 m 的直線 | 要在其上行駛的地圖目錄；兩個名稱是同一個參數 |
| `speed_controller_params:=` | 空 | 這次執行的速度控制器設定，以 YAML 對映表示：`'{kp_speed: 15.0, max_pwm_offset: 100}'` |
| `enable_object_recognition:=true` | `false` | 讓在 RViz 中放置的虛擬物件能到達規劃器 |
| `real_time_factor:=` | `1.0` | 模擬時鐘的速度 |
| `lockstep:=` | `true` | 讓時鐘等待速度迴路，於是負載高的電腦會讓模擬變慢，而不是跳過控制步驟 |
| `rviz:=` | `true` | `false` 會在沒有 RViz 的情況下執行 |

模擬車是 `individual_params` 的 `sim` 實例（`vehicle_id:=sim`），絕不是實體車。它無法從命令列更改。

## 與實車的差異

- **速限提高了。** 這種執行方式的規劃最高到 11.5 m/s 與 2.5 m/s²（車上的堆疊：4.17 m/s 與 1.0 m/s²），以便在速度控制器的整個範圍內測試它。
- **馬達強得多。** 模型的極速約為 12 m/s。它的馬達數值是典型值，不是 AutoSDV 車輛的量測值。
- **調校結果無法沿用。** 模擬器把迴路週期交給速度控制器作為時間步長；車上的預設啟動則使用距離上一次速度回報的時間，這使得同一個 `ki_speed` 的作用強了約三倍。請在車上調校車輛：[車輛致動與速度控制](../tutorial/09-drive-the-vehicle.md)。
- **姿態是精確的。** 沒有會出錯的定位。

## 資源用量

在四個 CPU 核心上、不開 RViz 量測：約 2.6 GiB 記憶體與 1.6 個核心。

## 疑難排解

| 症狀 | 原因或處理方式 |
|---|---|
| 模擬比真實時間慢 | 在 `lockstep:=true` 且有負載時屬正常：時鐘會等待速度迴路 |
| 電腦休眠過或某個節點暫停過之後，時序不正確 | 超過 2 s 的暫停會讓時鐘交握在這次執行的剩餘期間終止；請重新啟動模擬器 |
| 虛擬物件被忽略 | 加上 `enable_object_recognition:=true` |
| 網頁介面打不開 | 連接埠 8081 已被佔用；請設定 `RC_SIM_WEB_ADDR` |
