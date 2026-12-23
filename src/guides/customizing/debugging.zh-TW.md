<!--
Translation Metadata:
- Source file: debugging.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 啟動與行駛除錯

用車的時間很寶貴，而在車上執行是得知任何事情最慢的方法。本頁說明工作的順序、每個階段的工具，以及用來找出車輛為什麼無法進入自動駕駛，或進入了卻不移動的檢查。一般的 ROS 2 檢視工具見[執行時檢視](../../concepts/inspecting.md)。

## 除錯循環

讓修改依序經過這些階段，只有在前一階段可行時才往下一階段推進。

| 階段 | 指令 | 會用到 | 無法呈現 |
|---|---|---|---|
| 路徑規劃模擬器 | `just sim planning map_path:=MAP_DIR` | 在你的地圖上的路線規劃、行為與動作規劃、控制；沒有感測器，不需要 GPU | 定位、感知、真實的車輛動力學 |
| [RC 模擬器](../rc-simulator.md) | `just sim rc map:=MAP_DIR` | 上述各項，加上真實的車輛介面與車輛的模型 | 感測器 |
| bag 重播 | `just map replay car_b MAP_DIR BAG` | 以錄製的感測器資料、依 bag 的時鐘執行定位與感知；結束時給出定位報告 | 閉迴路駕駛 |
| 車輛 | `just launch "vehicle_id:=car_b map_path:=MAP_DIR ..."`，並在第二個終端機執行 `just map record --vehicle-id car_b --kind run --map MAP_DIR` | 全部 | 沒有隱藏任何東西，但反覆嘗試很慢 |

兩種模擬器都會載入車輛自己的規劃檔，所以規劃的修改會先在那裡顯現。兩者都不會啟動[整體速限](planning-recipes.md#速度層級)。

`just map replay` 使用 `localization_preset:=indoor pose_source:=ndt use_gnss:=false`。如果車輛當時以其他設定執行，請把它們加在 bag 之後（`pose_source:=cuda_ndt`），否則重播所量測的就不是當時駕駛的那個堆疊。錄製必須從地圖的原點開始；否則請傳入起始姿態，例如 `SEED_POSE="1.0 -0.5 3.14" just map replay ...`。

**每次在車上執行都要錄製**：有了 bag，你就能在桌前重現失效。同一時間只能有一個 `ros2 bag record` 在執行（見下方的症狀）。

## 工具

| 工具 | 用途 |
|---|---|
| play_launch 網頁介面，`http://<car>:8081` | 每個節點的狀態、日誌與資源用量；節點從未宣告的參數之類的問題；重新啟動你終止的節點 |
| `play_log/latest/node/<name>/{out,err,cmdline}` | 事後查看節點的輸出與命令列 |
| `just tool preflight` | 讀取執行中的堆疊並逐步走過下方的階梯，每一步顯示 PASS / WARN / FAIL 與提示；只要有任何 FAIL 就以 1 結束。它只讀取：不呼叫服務，也不發佈任何東西。`--window 5` 會取樣頻率 5 s，而不是 3 s |
| `just tool rviz` | 在第二個終端機以 AutoSDV 的版面開啟 RViz |
| `just tool tui` | 終端機監控器：定位、路線、操作模式、姿態、速度、NDT 統計；能使用 [`scripts/testing/drive/poses.json`]([[ autosdv_src ]]/scripts/testing/drive/poses.json) 中的姿態來初始化、設定路線與啟用自動駕駛 |
| `just tool plotjuggler` | 把主題對時間作圖 |
| [`scripts/testing/localization/`]([[ autosdv_src ]]/scripts/testing/localization) | NDT 診斷，即時與離線；它的 [`README.md`]([[ autosdv_src ]]/README.md) 說明每個數字的意義 |
| AutoSDV 的 [`docs/guides/mrm_troubleshooting.md`]([[ autosdv_src ]]/docs/guides/mrm_troubleshooting.md) | 緊急停車（MRM）：原因，以及閱讀日誌的流程 |

![play_launch 網頁介面](../../figures/guides/customizing/play-launch-webui.webp)

*play_launch 網頁介面的 Health 分頁：節點與容器數量、CPU 與記憶體、某個節點突然湧出的錯誤，以及啟動檔設定了但節點從未宣告的每個參數，後者通常表示鍵名拼錯了。*

## 無法進入自動駕駛的檢查階梯

當 AUTO 按鈕維持灰色，或車輛處於 AUTONOMOUS 卻不移動時，請在第二個終端機執行 `just tool preflight`。它適用於車上、`just sim rc`、路徑規劃模擬器或重播。

![just tool preflight 的輸出](../../figures/guides/customizing/preflight.webp)

*在一台已進入自動駕駛但不移動的車上執行 `just tool preflight`：MRM 那一步失敗並指出原因。這裡是規劃驗證器拒絕了一條航向跳動太快的軌跡，也就是[迴轉弦線問題](planning-recipes.md#路線迴轉與-ad-api-腳本)。*

**第一個 FAIL 就是要修正的那一步**；它下方的通常只是它的後果。若要手動檢查某一步，每一步都是一道指令，在於你的複製中開啟的終端機執行：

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

第 3 步失敗時，`ros2 topic echo --once /system/operation_mode/availability` 會顯示哪個模式不可用，而網頁介面會顯示哪些節點沒有在執行。目標與起點位於同一個 lanelet 的路線永遠不會變為可用：請把目標放在起點的*前一個* lanelet（見 [RC 規劃檔](settings.md#rc-規劃檔)的 `README.md` 中的「one goal per lap」）。

## 症狀、原因與檢查

| 症狀 | 常見原因 | 檢查 |
|---|---|---|
| 啟動參數沒有效果 | 名稱拼錯，或某個 include 明確設定了它 | 在 `play_launch dump` 中閱讀該節點的條目（[設定](settings.md#已載入參數的檢視)） |
| 編輯過的規劃檔沒有效果 | 在 `autosdv_launch` 中編輯了車輛描述會覆寫的七個檔案之一 | [RC 規劃檔](settings.md#rc-規劃檔) |
| MRM 反覆開關，或啟動後不久就進入 EMERGENCY | EKF 的姿態輸入逾時：NDT 沒有發佈，或太慢 | `ros2 topic hz /localization/pose_twist_fusion_filter/pose` |
| 一按 AUTO 就進入 MRM | 沒有路線，或沒有初始姿態 | 階梯第 1-2 步 |
| 已定位且已設定路線，AUTO 仍不可用 | 有兩個 `ros2 bag record` 在執行：兩者都是節點 `/rosbag2_recorder`，因此節點重複檢查會回報錯誤 | `ros2 node list \| grep rosbag2_recorder` |
| 使用 `launch_perception:=false` 時 AUTO 不可用 | 行為規劃在等待佔據網格；AEB 在等待障礙物點雲 | `ros2 topic hz /perception/occupancy_grid_map/map`；讓感知保持開啟 |
| 車輛在牆或人前方好幾公尺就停下 | 某個障礙物模組的餘裕，是依全尺寸車輛設定的 | `ros2 topic echo /api/planning/velocity_factors`；[規劃秘訣](planning-recipes.md) |
| 工作站上沒有任何節點啟動 | `net.core.rmem_max` 對 DDS 設定檔來說太小 | `sysctl net.core.rmem_max` |
| 第二個終端機看不到主題 | 兩個終端機使用不同的中介軟體 | 在兩邊執行 `echo $RMW_IMPLEMENTATION`；進入複製目錄，讓 direnv 設定它 |
| 在有迴轉的路線上，車輛進入自動駕駛後不久就停住不再走；診斷指出 `trajectory_validation_relative_angle` | 速度平滑器稀疏的重新取樣把迴轉變成弦線（已在 RC 規劃檔中修正；換用另一個 `vehicle_model` 時會回到 Autoware 的數值） | [迴轉](planning-recipes.md#路線迴轉與-ad-api-腳本) |
| 轉向看起來無力，轉彎比規劃的更寬 | 預設的 `tire_angle_to_steer_ratio` 在 0.05 rad 就讓伺服飽和；每台車都需要在自己的 `actuator.param.yaml` 中有量測得到的數值 | AutoSDV 的 [`docs/known-config-defects.md`]([[ autosdv_src ]]/docs/known-config-defects.md) §8 |
| ZED 節點停在 `CAMERA OPENING` | `DISPLAY` 是空的或已失效 | AutoSDV 的 [`docs/guides/zed_camera.md`]([[ autosdv_src ]]/docs/guides/zed_camera.md) |
| 第一次啟動要花好幾分鐘，或感知引擎每次啟動都重新建置 | 缺少 TensorRT 引擎，或模型目錄不可寫入 | `just setup-autoware-data`，然後 `just build-engines` |
| 對執行中的堆疊編輯參數沒有效果 | 參數在啟動時讀取 | 重新啟動堆疊（速限檔是唯一的例外） |
