<!--
Translation Metadata:
- Source file: debugging.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 啟動與行駛除錯

車輛為什麼無法進入自動駕駛，或進入了卻不移動，以及該依什麼順序檢查。一般的 ROS 2 檢視工具見[執行時檢視](../../concepts/inspecting.md)。

## 除錯循環

修改只有在前一階段可行時才往下一階段推進；在車上是得知任何事情最慢的方法。

| 階段 | 指令 | 會用到 | 無法呈現 |
|---|---|---|---|
| 路徑規劃模擬器 | `just sim planning map_path:=MAP_DIR` | 在你的地圖上的規劃與控制；沒有感測器，不需要 GPU | 定位、感知、車輛動力學 |
| [RC 模擬器](../rc-simulator.md) | `just sim rc map:=MAP_DIR` | 上述各項，加上真實的車輛介面與車輛模型 | 感測器 |
| bag 重播 | `just map replay my_car MAP_DIR BAG` | 以錄製的資料執行定位與感知；結束時給出定位報告 | 閉迴路駕駛 |
| 車輛 | `just launch "vehicle_id:=my_car map_path:=MAP_DIR ..."`，並在第二個終端機執行 `just map record --vehicle-id my_car --kind run --map MAP_DIR` | 全部 | 沒有，但反覆嘗試很慢 |

兩種模擬器都會載入車輛自己的規劃檔，所以規劃的修改會先在那裡顯現。兩者都不會啟動[整體速限](planning-recipes.md#速度層級)。

`just map replay` 使用 `localization_preset:=indoor pose_source:=ndt use_gnss:=false`；如果車輛當時以其他設定執行，請把它們加在 bag 之後（`pose_source:=cuda_ndt`）。不是從地圖原點開始的錄製需要傳入起始姿態：`SEED_POSE="1.0 -0.5 3.14" just map replay ...`。

**每次在車上執行都要錄製**，以便在桌前重現失效；同一時間只能有一個 `ros2 bag record`（見下方的症狀）。

## 工具

| 工具 | 用途 |
|---|---|
| play_launch 網頁介面，`http://<car>:8081` | 每個節點的狀態、日誌與資源用量；節點從未宣告的參數；重新啟動你終止的節點 |
| `play_log/latest/node/<name>/{out,err,cmdline}` | 事後查看節點的輸出與命令列 |
| `just tool preflight` | 在執行中的堆疊上逐步走過下方的階梯，每一步顯示 PASS / WARN / FAIL 與提示；有任何 FAIL 就以 1 結束；唯讀。`--window 5` 會取樣頻率 5 s，而不是 3 s |
| `just tool rviz` | 以 AutoSDV 的版面開啟 RViz |
| `just tool tui` | 監控定位、路線、模式、姿態、速度與 NDT 的終端機工具；能使用 [`scripts/testing/drive/poses.json`]([[ autosdv_src ]]/scripts/testing/drive/poses.json) 中的姿態來初始化、設定路線與啟用自動駕駛 |
| `just tool plotjuggler` | 把主題對時間作圖 |
| [`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization) | NDT 診斷，即時與離線；它的 [`README.md`]([[ autosdv_src ]]/README.md) 說明每個數字的意義 |
| AutoSDV 的 [`docs/guides/mrm_troubleshooting.md`]([[ autosdv_src ]]/docs/guides/mrm_troubleshooting.md) | 緊急停車（MRM）：原因，以及閱讀日誌的流程 |

![play_launch 網頁介面](../../figures/guides/customizing/play-launch-webui.webp)

*play_launch 網頁介面的 Health 分頁，包括啟動檔設定了但節點從未宣告的參數，這通常表示鍵名拼錯了。*

## 無法進入自動駕駛的檢查階梯

當 AUTO 維持灰色，或車輛處於 AUTONOMOUS 卻不移動時，請在第二個終端機執行 `just tool preflight`，車上、模擬器或重播都可以。

![just tool preflight 的輸出](../../figures/guides/customizing/preflight.webp)

*已進入自動駕駛卻不移動的車：MRM 那一步指出規劃驗證器拒絕了軌跡，即[迴轉弦線問題](planning-recipes.md#路線迴轉與-ad-api-腳本)。*

**修正第一個 FAIL**；它下方的通常只是它的後果。手動檢查時，在於你的複製中開啟的終端機執行：

| # | 條件 | 檢查 | 預期 |
|---|---|---|---|
| 1 | 定位已初始化 | `ros2 topic echo --once /api/localization/initialization_state` | `state: 3`（INITIALIZED） |
| 2 | 已設定路線 | `ros2 topic echo --once /api/routing/state` | `state: 2`（SET） |
| 3 | 自動駕駛模式可用 | `ros2 topic echo --once /api/operation_mode/state` | `is_autonomous_mode_available: true` |
| 4 | 沒有緊急狀況 | `ros2 topic echo --once /system/fail_safe/mrm_state` | `state: 1`（NORMAL）；同樣的內容也在 `/api/fail_safe/mrm_state` |
| 5 | Autoware 的狀態 | `ros2 topic echo --once /autoware/state` | 按 AUTO 之前是 `4`（WAITING_FOR_ENGAGE），之後是 `5`（DRIVING）；`1`-`3`：初始化中、沒有路線、仍在規劃 |
| 6 | 規劃產生了有效的軌跡 | `ros2 topic hz /planning/scenario_planning/trajectory`；`ros2 topic echo --once /planning/planning_validator/validation_status` | 正在發佈；驗證通過 |
| 7 | 速限大於零 | `ros2 topic echo --once /planning/scenario_planning/max_velocity_default` | 你的限制，單位 m/s |
| 8 | 沒有東西把速度壓在 0 | `ros2 topic echo /api/planning/velocity_factors` | 若有模組讓車停住，會指出是哪一個 |
| 9 | 控制沒有被擋住 | `ros2 topic echo --once /control/control_validator/validation_status`；AEB 見 `play_log/latest/node/autonomous_emergency_braking/err` | 通過；AEB 沒有觸發 |
| 10 | 命令有到達車輛 | `ros2 topic hz /control/command/control_cmd` | 穩定發佈，且不為零 |

第 3 步失敗時，`ros2 topic echo --once /system/operation_mode/availability` 會顯示哪個模式不可用，而網頁介面會顯示哪些節點沒有在執行。位於起點 lanelet 的目標永遠不會變為可用：請把它放在起點的*前一個* lanelet（見 [RC 規劃檔](settings.md#rc-規劃檔)的 `README.md` 中的「one goal per lap」）。

## 症狀、原因與檢查

| 症狀 | 常見原因 | 檢查 |
|---|---|---|
| 啟動參數沒有效果 | 名稱拼錯，或某個 include 明確設定了它 | 在 `play_launch dump` 中閱讀該節點的條目（[設定](settings.md#已載入參數的檢視)） |
| 編輯過的規劃檔沒有效果 | 編輯的是 RC 規劃檔在 `autosdv_launch` 中的那一份 | [RC 規劃檔](settings.md#rc-規劃檔) |
| MRM 反覆開關，或啟動後不久就進入 EMERGENCY | EKF 的姿態輸入逾時：NDT 沒有發佈或太慢 | `ros2 topic hz /localization/pose_twist_fusion_filter/pose` |
| 一按 AUTO 就進入 MRM | 沒有路線，或沒有初始姿態 | 階梯第 1-2 步 |
| 已定位且已設定路線，AUTO 仍不可用 | 兩個 `ros2 bag record` 都叫 `/rosbag2_recorder`，觸發節點重複檢查 | `ros2 node list \| grep rosbag2_recorder` |
| 使用 `launch_perception:=false` 時 AUTO 不可用 | 行為規劃在等待佔據網格；AEB 在等待障礙物點雲 | `ros2 topic hz /perception/occupancy_grid_map/map`；讓感知保持開啟 |
| 車輛在牆或人前方好幾公尺就停下 | 依全尺寸車輛設定的障礙物餘裕 | `ros2 topic echo /api/planning/velocity_factors`；[規劃秘訣](planning-recipes.md) |
| 工作站上沒有任何節點啟動 | `net.core.rmem_max` 對 DDS 設定檔來說太小 | `sysctl net.core.rmem_max` |
| 第二個終端機看不到主題 | 中介軟體不同 | 在兩邊執行 `echo $RMW_IMPLEMENTATION`；進入複製目錄，讓 direnv 設定它 |
| 在有迴轉的路線上，進入自動駕駛後不久就停住不再走；診斷指出 `trajectory_validation_relative_angle` | 速度平滑器稀疏的重新取樣把迴轉變成弦線（已在 RC 規劃檔中修正，換用另一個 `vehicle_model` 時則沒有） | [迴轉](planning-recipes.md#路線迴轉與-ad-api-腳本) |
| 轉向無力，轉彎比規劃的更寬 | 預設的 `tire_angle_to_steer_ratio` 在 0.05 rad 就讓伺服飽和；每台車都需要在 `actuator.param.yaml` 中有量測得到的數值 | AutoSDV 的 [`docs/known-config-defects.md`]([[ autosdv_src ]]/docs/known-config-defects.md) §8 |
| 對執行中的堆疊編輯參數沒有效果 | 參數在啟動時讀取 | 重新啟動堆疊（速限檔是唯一的例外） |

感測器與安裝方面的症狀，例如 ZED 停住、或引擎每次啟動都重新建置，見[感測器疑難排解](../sensor-integration/troubleshooting.md)與安裝頁面的[疑難排解](../../getting-started/installation/recommended.md#疑難排解)。
