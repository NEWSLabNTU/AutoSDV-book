<!--
Translation Metadata:
- Source file: rc-simulator.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# RC 模擬器

`just sim rc` 透過車輛自己的車輛介面駕駛一台模擬車：Autoware 的規劃與控制和在車上一樣，真實的致動器節點產生 PWM 計數，而車輛模型（ESC、馬達、電池、輪胎、霍爾感測器）以輪速感測器的邊緣訊號與姿態回應。不需要車、感測器或 GPU。

![just sim rc 執行的內容](../figures/diagrams/rc-sim.webp)

## 模擬器比較

| 模擬器 | 指令 | 真實的部分 | 模擬或缺少的部分 |
|---|---|---|---|
| [路徑規劃模擬](../tutorial/02-planning-simulation.md) | `just coss planning-sim` | 規劃、控制 | 車輛是簡單的運動模型；沒有車輛介面 |
| **RC 模擬器** | `just sim rc` | 規劃、控制、車輛介面 | 車輛與它的馬達；沒有感測、定位或感知 |
| [記錄重播模擬](../tutorial/03-logging-simulation.md) | `just coss logging-sim` | 感測、定位、感知 | 錄製的行駛；沒有東西被駕駛 |

它涵蓋 Autoware 的命令與車輪之間的一切：速度控制器、ESC 的死區、煞車、在停止線上停車、致動器的安全行為。

## 用法

```bash
just sim rc
just sim rc rviz:=false
just sim rc map:=data/my_site      # 你自己的地圖目錄
```

在 RViz 中，於賽道終點設定 **2D Goal Pose**，然後啟用自動駕駛。初始姿態已設定好：賽道的起點，或在你自己的地圖上為原點，朝向 +x。在封閉迴圈上，於起點後方約 1 m 設定目標即可行駛一整圈。`play_launch` 的網頁介面位於連接埠 8081；若另一個堆疊已使用它，請設定 `RC_SIM_WEB_ADDR`（例如 `127.0.0.1:8092`）。

## 啟動參數

| 參數 | 預設值 | 意義 |
|---|---|---|
| `map:=DIR` 或 `track:=DIR` | 一段 131 m 的直線 | 地圖目錄（兩個名稱，同一個參數） |
| `speed_controller_params:=` | 空 | 這次執行的速度控制器設定，以 YAML 對映表示：`'{kp_speed: 15.0, max_pwm_offset: 100}'` |
| `enable_object_recognition:=true` | `false` | 讓在 RViz 中放置的虛擬物件能到達規劃器 |
| `real_time_factor:=` | `1.0` | 模擬時鐘的速度 |
| `lockstep:=` | `true` | 時鐘等待速度迴路，於是負載會讓模擬變慢，而不是跳過控制步驟 |
| `rviz:=` | `true` | `false` 會在沒有 RViz 的情況下執行 |

模擬車是 `individual_params` 的 `sim` 實例（`vehicle_id:=sim`），絕不是實體車，且無法從命令列更改。

## 與實車的差異

- **速限提高** 到 11.5 m/s 與 2.5 m/s²（車上的堆疊：4.17 m/s 與 1.0 m/s²），以在整個範圍內測試速度控制器。
- **馬達強得多**，極速約 12 m/s；其數值是典型值，不是 AutoSDV 車輛的量測值。
- **調校結果無法沿用。** 模擬器的控制器時間步長是迴路週期；車上的預設啟動則使用距離上一次速度回報的時間，使同一個 `ki_speed` 強了約三倍。請在車上調校車輛：[車輛致動與速度控制](../tutorial/09-drive-the-vehicle.md)。
- **姿態是精確的**：沒有會出錯的定位。

## 資源用量

在四個 CPU 核心上、不開 RViz：約 2.6 GiB 記憶體與 1.6 個核心。

## 疑難排解

| 症狀 | 原因或處理方式 |
|---|---|
| 模擬比真實時間慢 | 在 `lockstep:=true` 且有負載時屬正常：時鐘會等待速度迴路 |
| 電腦休眠過或某個節點暫停過之後，時序不正確 | 超過 2 s 的暫停會讓時鐘交握在這次執行的剩餘期間終止；請重新啟動模擬器 |
| 虛擬物件被忽略 | 加上 `enable_object_recognition:=true` |
| 網頁介面打不開 | 連接埠 8081 已被佔用；請設定 `RC_SIM_WEB_ADDR` |
