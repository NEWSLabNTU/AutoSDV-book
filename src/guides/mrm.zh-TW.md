<!--
Translation Metadata:
- Source file: mrm.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 最小風險操作

**最小風險操作**（minimum risk manoeuvre，MRM）是 Autoware 在無法再安全行駛時自行執行的停車。它在每一次 AutoSDV 啟動時都是啟用的。

## 車輛停車機制

有好幾種機制能讓車子停下。遇到原因不明的停車時，先把它們分辨清楚。

| 機制 | 由誰決定 | 對什麼作出反應 |
|---|---|---|
| **MRM** | `mrm_handler`，依據診斷圖 | 堆疊已不適合行駛：主題沒有訊息、模組失效、失去定位 |
| **AEB** | `autonomous_emergency_braking` | 預測路徑上的障礙物 |
| 命令閘門緊急狀態 | `vehicle_cmd_gate` | 緊急旗標，或命令路徑上過時的心跳 |
| 致動器安全停車 | [車輛介面](./vehicle-control/overview.md#安全停車) | 0.3 s 沒有控制命令、0.5 s 沒有速度回報，或馬達受到驅動卻沒有輪速 |

本頁說明第一種。

## 觸發鏈

當 *自動駕駛模式不再可用* 時，MRM 就會開始。這是由一棵診斷樹計算出的是非值：

1. **每個模組的診斷**送進 `diagnostic_graph_aggregator`。
2. **`diagnostic_graph_aggregator`** 評估 `/autoware/modes/autonomous`：map AND
   localization AND planning AND perception AND control AND vehicle AND system。
3. **`converter_node`** 把結果轉成 `/system/operation_mode/availability`。
4. **`mrm_handler`** 在自動模式不可用時，或在 `timeout_operation_mode_availability`
   （0.5 秒）內沒有收到可用性訊息時，啟動 MRM。
5. **一個 MRM operator** 執行停車。

**任何一個分支都能讓車輛停下。** 停止發佈的感知節點和定位失效一樣會觸發 MRM。請閱讀整張圖，而不是只看你懷疑的那個分支。

接著，停車會以兩種方式到達車輛：

| 行為 | 路徑 |
|---|---|
| 舒適停車 | operator 在 `/planning/scenario_planning/max_velocity_candidates` 上發佈速度限制，由規劃器減速 |
| 緊急停車 | operator 發佈 `/system/emergency/control_cmd`，由 `vehicle_cmd_gate` 轉送。致動器也會讀取 `/system/fail_safe/mrm_state`，並直接據此煞車 |

診斷圖是一組 YAML 檔案，位於 [`src/launcher/autosdv_launch/config/system/diagnostics/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/system/diagnostics)：

| 啟動 | 診斷圖 |
|---|---|
| 預設 | `autoware-main.yaml`，與 Autoware 的檔案相同 |
| `pose_source:=mcl` | `mcl-main.yaml` |

原廠的診斷圖需要點雲地圖與 NDT 匹配器，而 `mcl` 兩者都沒有。啟動檔會自行選擇診斷圖。

## MRM 監看

`just tool preflight` 會讀取 MRM 狀態，並指出阻擋自動駕駛模式的診斷圖單元。請從它開始。RViz 與 `just tool tui` 不會顯示 MRM 狀態。

| 主題 | 顯示 |
|---|---|
| `/system/fail_safe/mrm_state` | 狀態與行為 |
| `/system/operation_mode/availability` | 哪些模式可用 |
| `/diagnostics_agg` | 每一項診斷；`ros2 run rqt_robot_monitor rqt_robot_monitor` 會在視窗中顯示它 |

## MRM 狀態

`/system/fail_safe/mrm_state` 的型別是 `autoware_adapi_v1_msgs/msg/MrmState`。`ros2 topic echo` 印出的是數字：

| `state` | 意義 |
|---|---|
| 1 `NORMAL` | 沒有操作 |
| 2 `MRM_OPERATING` | 正在執行操作 |
| 3 `MRM_SUCCEEDED` | 操作已完成，車輛已停止 |
| 4 `MRM_FAILED` | 操作無法執行 |

| `behavior` | 意義 |
|---|---|
| 1 `NONE` | 未選定操作 |
| 2 `EMERGENCY_STOP` | 用力煞車 |
| 3 `COMFORTABLE_STOP` | 緩和減速 |
| 4 `PULL_OVER` | 離開車道並停車 |

**在 `NORMAL` 與 `MRM_OPERATING` 之間快速切換是一種症狀。** 某項診斷正反覆進出 ERROR，通常是因為某個主題偶爾延遲。請找出那個主題；不要去調 MRM 的參數。

## 車輛行為

| 行為 | 啟用 | 參數 |
|---|---|---|
| 靠邊停車 | 否（`use_pull_over: false`） | |
| 舒適停車 | 是（`use_comfortable_stop: true`） | `min_acceleration` -1.0 m/s²，jerk 在 ±0.3 m/s³ 以內 |
| 緊急停車 | 永遠啟用 | `target_acceleration` -2.5 m/s²，`target_jerk` -1.5 m/s³ |

- **預期會是緊急停車，而不是舒適停車。** 診斷圖對舒適停車所要求的分支與自動駕駛模式相同，所以任一分支失效會讓兩者都不可用。
- **車子的煞車會比參數所寫的更重或更輕。** 緊急停車時，致動器會套用該車的 `brake_pwm`，最多 1.5 s，然後回到空檔。它不會依照加速度執行。
- **舒適停車不會觸發致動器的煞車**，除非車輛介面以 `emergency_stop_on_any_mrm:=true` 執行。
- 緊急狀態時，Autoware 會設定危險警示燈狀態（`turning_hazard_on.emergency: true`）。車上沒有燈。
- 原因消失後，緊急狀態不會被鎖住（`use_emergency_holding: false`）。

## 參數位置

實際生效的 MRM 參數採用 Autoware 的值，位於 [`src/launcher/autosdv_launch/config/system/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/system)：

- `mrm_handler/mrm_handler.param.yaml`
- `mrm_emergency_stop_operator/mrm_emergency_stop_operator.param.yaml`
- `mrm_comfortable_stop_operator/mrm_comfortable_stop_operator.param.yaml`

它們沒有對應的啟動參數。要更改某個值，請直接編輯該處的檔案，然後重新啟動堆疊（見[參數檔編輯](customizing/settings.md#參數檔編輯)）。系統不會讀取 `/opt/autoware` 之下的檔案。

## 定位準確度檢查

不確定的姿態也會觸發 MRM。當姿態的誤差橢圓太大時，`localization_error_monitor` 會回報錯誤：

| 參數 | 值 |
|---|---|
| `error_ellipse_size` | 1.5 m |
| `warn_ellipse_size` | 1.2 m |
| `error_ellipse_size_lateral_direction` | 0.3 m |
| `warn_ellipse_size_lateral_direction` | 0.25 m |

這項檢查對每一種 `pose_source` 都有效。這些值位於 [`src/launcher/autosdv_launch/config/localization/localization_error_monitor.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/localization/localization_error_monitor.param.yaml)。

!!! note "`mcl` 沒有對估計器本身的檢查"

    粒子濾波器不發佈任何診斷，所以無聲發散的濾波器不會引發任何診斷。頻率、準確度與 EKF 的檢查仍然適用。

## 停車診斷

`play_launch` 會為每個節點寫一份日誌。先看處理器，再尋找逾時的主題：

```bash
grep "MRM State" play_log/latest/node/mrm_handler/err
grep -E "timeout|ERROR" play_log/latest/node/topic_state_monitor_*/err | tail
```

| 原因 | 徵兆 | 處理方式 |
|---|---|---|
| 融合後的姿態延遲 | `topic_state_monitor_pose_twist_fusion_filter_pose` 回報逾時，而 MRM 反覆開啟與關閉 | 檢查 NDT 的執行時間與 CPU 負載。`/localization/pose_twist_fusion_filter/pose` 應以接近 50 Hz 執行 |
| 沒有路線 | 在你要求自動駕駛模式時 MRM 開始 | 設定初始姿態，等待定位，設定目標，等待軌跡，然後接合自動駕駛 |
| 沒有控制命令 | `/control/command/control_cmd` 沒有訊息 | 檢查 `/planning/scenario_planning/trajectory`：規劃沒有產生軌跡，或它的起點離車子太遠 |

延遲的姿態也會在其他日誌中造成追蹤誤差與被拒絕的軌跡。那些是結果。儲存庫中的 [`docs/guides/mrm_troubleshooting.md`]([[ autosdv_src ]]/docs/guides/mrm_troubleshooting.md) 列出每種失效的訊息。

## 停用系統組件與 MRM

沒有只針對 MRM 的開關。`launch_system:=false` 會移除整個系統組件，包括診斷圖與各項監控：

```bash
just launch vehicle_id:=car_b launch_system:=false
```

只在工作台上使用它，用來單獨執行感測或感知。**不要用它行駛。**

## 相關頁面

- [車輛控制總覽](./vehicle-control/overview.md)：致動器自己的安全停車
- [定位方法](./localization-methods.md)：`pose_source` 的各個值
- Autoware 的[失效安全設計](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture/fail-safe/)
