<!--
Translation Metadata:
- Source file: ndt-tuning.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# NDT 調校

NDT 是 `pose_source:=ndt` 與 `pose_source:=cuda_ndt` 背後的掃描匹配器，把姿態先驗、LiDAR 掃描與點雲地圖轉成修正後的姿態。當那個姿態錯了，本頁依序說明該檢查哪裡；通常 NDT 裡沒有東西需要改。

## 上游失敗

匹配器位於一條鏈的末端（TF、IMU、twist、EKF、點雲前處理、地圖），鏈上較早的環節*安靜地*壞掉時，它會*大聲地*失敗：例如缺少 IMU 的轉換會讓 EKF 停擺，NDT 便在過期的先驗上得到很差的分數。為了補償而調出的參數，在真正的故障修好後就是錯的。因此：**先證明整條鏈，再調匹配器**，即以下的順序。

## 可重複的重播

固定錄製檔、地圖、初始姿態與節點集合，然後每次只改一件事。COSS 錄製檔是固定素材；系統跑在模擬時間上，要等 bag 驅動時鐘，因此需要兩個終端機。

```bash
# 終端機 1：系統本身，等待時鐘
play_launch launch --web-addr 0.0.0.0:8081 \
  autosdv_launch logging_simulator.launch.yaml \
  map_path:="$PWD/data/COSS-map-planning" \
  pose_source:=ndt launch_perception:=false
```

```bash
# 終端機 2：錄製檔，驅動那個時鐘
ros2 bag play data/rosbags/outdoor_20251226_153115 --clock
```

捷徑：

```bash
just coss logging-sim        # cpu 路徑（pose_source:=ndt）；用 `gpu` 走 cuda_ndt
just coss play-rosbag        # --clock 不是選配，而這個 recipe 知道這件事
```

讓多次執行可以比較：

- **刻意設定初始姿態**，不要交給 GNSS，它的自動初始化每次落點相差約 5 m；見[定位診斷](./localization-diagnostics.md#自動姿態種子)。
- **關掉你不在研究的東西**：`launch_perception:=false` 移除 TensorRT 引擎編譯及其 GPU 爭用。
- **以 `just build` 做 release 建置**：debug 版的 `cuda_ndt_matcher` 大約慢十倍並會丟掉掃描，看起來像調校問題。

## 參數檔

兩個 pose source 有各自的參數檔，數值也不同；改錯檔案是「什麼都沒改到」最常見的原因。

| `pose_source` | 參數檔 |
|---|---|
| `ndt` | [`src/launcher/autosdv_launch/config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml) |
| `cuda_ndt` | [`src/localization/cuda_ndt_matcher/src/cuda_ndt_matcher_launch/config/cuda_scan_matcher.param.yaml`](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6cd9cca6927c58c5c86f8879f775779c830fbff0/src/cuda_ndt_matcher_launch/config/cuda_scan_matcher.param.yaml) |
| 兩者皆同，搭配 `localization_preset:=indoor` | [`src/launcher/autosdv_launch/config/localization/indoor/ndt_scan_matcher_builtin.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/localization/indoor/ndt_scan_matcher_builtin.param.yaml) |

輸入鏈（crop box、voxel grid、random downsample）以同樣方式分開，位於前兩個檔案旁的 `pointcloud_preprocessor/` 目錄；室內 preset 以 `indoor/` 中自己的檔案取代 voxel grid 與 random downsample 的檔案。`ndt_param_file:=` 與 `cuda_ndt_param_file:=` 可為單次執行指定另一個檔案。

有了 `--symlink-install`，編輯會在下次啟動時生效，不需重新建置。多個檔案同名，所以請問正在執行的節點實際載入了什麼：

```bash
ros2 param get /localization/pose_estimator/ndt_scan_matcher ndt.resolution
ros2 param get /localization/util/crop_box_filter_measurement_range max_x
```

## 診斷順序

### 1. 匹配器啟用狀態

若初始化失敗，NDT 會一直關閉且不會重試，而 EKF 繼續推算、車輛照樣在地圖上移動，所以看不出任何問題。請確認匹配器已啟用，而不只是還活著：

```bash
python3 scripts/testing/localization/check_ndt_activated.py
```

離開碼 0 代表已啟用。否則就停在這裡：改任何參數都沒有意義。

### 2. 先驗鏈健康狀態

NDT 修正 EKF 交給它的先驗，先驗過期時，無論匹配器怎麼做，匹配都會變差。

```bash
ros2 topic hz /sensing/imu/imu_data
ros2 topic hz /localization/twist_estimator/twist_with_covariance
ros2 topic hz /localization/kinematic_state
ros2 run tf2_ros tf2_echo base_link <sensor_frame>
python3 scripts/testing/localization/check_imu_velocity.py   # 軸向、正負號、尺度、缺口
```

這裡出現零頻率的主題或無法解析的 TF，就是 bug。也要讀*其他*節點的 log（`play_log/latest/node/*/err`）：缺少 IMU 轉換只會出現在 `imu_corrector` 的 log 中，而 `ndt_scan_matcher` 只回報分數偏低。

### 3. 獨立的姿態品質

NDT 自己的分數無法告訴你 NDT 是否正確。要用與它無關的參照：

| 問題 | 獨立參照 |
|---|---|
| yaw 的*轉動*正確嗎？ | 在同一段時間窗內積分陀螺儀 |
| yaw 的*指向*正確嗎？ | 對地航跡角，且僅限直線路段 |
| 距離對嗎？ | 輪速里程，以及地圖本身的尺度 |
| 姿態吻合真實世界嗎？ | 掃描對地圖的最近鄰距離 |
| 地圖在遠處可信嗎？ | 從多個姿態觀察同一個地圖網格 |

其中兩項已寫成腳本：

```bash
python3 scripts/testing/localization/ndt_quality_report.py    # 散布、yaw 步進、init-to-result
python3 scripts/testing/localization/ndt_alignment_report.py  # 掃描對地圖殘差
```

### 4. 參數

每次執行只改一個變數。兩個原因互相混淆時，用 2x2 交叉：在 COSS 地圖上，把解析度與裁切範圍交叉之後，推翻了單看任一項所得的結論。

## 指標

| 數字 | 它是什麼 | 健康時 |
|---|---|---|
| 已發佈姿態數 | 通過收斂門檻的影格 | 每次掃描一筆，約 10 Hz |
| 最糟發佈間隔 | 姿態估計器最長的沉默 | 約 0.1 s |
| `initial_to_result_distance` | NDT 必須把先驗搬多遠 | 停車時接近零；行進時小而*穩定* |
| 位置散布 | 每幀相對於局部平滑路徑的偏離 | 對著靜態地圖抖動的姿態即使分數好也是錯的 |
| yaw 步進 | 相鄰影格間的航向變化 | 沒有孤立的大跳動 |
| `iteration_num` | 每次掃描的最佳化步數 | 偏低的個位數；卡在上限代表根本沒有姿態 |
| `exe_time_ms` | 一次掃描匹配 | 遠小於 100 ms 的掃描週期 |
| NVTL | 每點平均擬合分數 | 高於門檻且有餘裕，僅此而已（見下） |

`initial_to_result_distance` 是資訊量最大的單一數字。停車時接近零、行進時大得多，代表問題在預測路徑（twist 尺度、IMU 或某個外參），而不在匹配器：在 COSS 錄製檔上，修正輪速尺度與 LiDAR 安裝 yaw 後，行進值從 0.819 m 降到 0.049 m，沒有動任何 NDT 參數。

## NVTL 作為收斂門檻

當 `nearest_voxel_transformation_likelihood` 通過 `converged_param_nearest_voxel_transformation_likelihood` 時才發佈該影格。它是*門檻*而非準確度指標，最大化它會把答案反過來：

- **它隨 `ndt.resolution` 升高**，準確度卻下降：在 COSS 地圖上，解析度 4.0 的分數高於 2.0，位置散布卻是五倍。
- **較寬的 crop box 會拉低它**，同時改善姿態：放寬 crop box 讓 yaw 誤差減半。

請改用位置散布、yaw 步進、`initial_to_result_distance` 與發佈連續性來排序。**NVTL 偏低代表先驗不好的機率，至少與匹配器不好一樣高**，所以先往上游看。絕對分數只在同一個建置內可比：**從你正在跑的建置重新推導門檻**，絕不要跨版本、地圖、解析度或降採樣點數沿用。

## 調校參數

| 參數 | 什麼時候動它 | 不要拿它來 |
|---|---|---|
| `ndt.resolution` | 地圖的點密度真的改變了 | 換取 NVTL 餘裕 |
| `converged_param_nearest_voxel_transformation_likelihood` | 你已重新量測*這個*建置的分數分布 | 掩蓋先驗不良的症狀 |
| crop box `min/max_x`、`min/max_y` | 地圖遠場經量測是好的，且 yaw 約束不足 | 補償被縮放錯的 twist |
| `random_downsample_filter.sample_num` | `exe_time_ms` 有餘裕，或沒有 | 修正準確度問題 |
| `ndt.max_iterations` | `exe_time_ms` 在掃描週期內還有寬裕空間 | 修正因先驗過期造成的不收斂 |
| `initial_pose_estimation.particles_num` | 蒙地卡羅初始化不可靠 | 改善追蹤 |

請把 `ndt.max_iterations` 維持在 Autoware 的值 30。Autoware 會把達到上限的影格視為未收斂而丟棄，所以過低的上限（AutoSDV 曾隨附 15）會完全不發佈姿態，而 EKF 讓系統看起來仍在定位；此時 log 會出現 `The number of iterations has reached its upper limit.`

### 預設值

取自那兩個參數檔；CUDA 檔案在每個數值旁的註解中附上量測資料。

| 參數 | `ndt` | `cuda_ndt` |
|---|---|---|
| `ndt.resolution` | 4.0 | 2.0 |
| `ndt.max_iterations` | 30 | 30 |
| `ndt.trans_epsilon` | 0.01 | 0.01 |
| `ndt.step_size` | 0.1 | 0.1 |
| `ndt.num_threads` | 4 | 4 |
| `converged_param_nearest_voxel_transformation_likelihood` | 2.2 | 2.0 |
| `validation.skipping_publish_num` | 5 | 5 |
| `validation.critical_upper_bound_exe_time_ms` | 100.0 | 100.0 |
| `sensor_points.required_distance` | 10.0 | 10.0 |
| `initial_pose_estimation.particles_num` | 200 | 200 |
| crop box `min/max_x`、`min/max_y` | ±40.0 | ±60.0 |
| voxel grid `voxel_size_*` | 0.5 | 0.5 |
| `random_downsample_filter.sample_num` | 2000 | 5000 |

!!! warning "兩邊的解析度不一致，而量測結果支持 2.0"

    在 COSS 地圖上，解析度 2.0 在每一項姿態品質指標上都勝過 4.0。`cuda_ndt` 隨附 2.0，內建的 `ndt` 路徑仍是 4.0；在 `ndt` 路徑上調校時，請先試 2.0。

`cuda_ndt` 有四個 CPU 路徑沒有的參數：

- `ndt.use_line_search`（`true`）：批次平行線搜尋，可減少約四分之一的迭代次數。
- `score_estimation.compute_before_scores`（`false`）：也在初始姿態上計分，顯示 NDT 把姿態搬了多遠，代價幾乎等於多做一次對位。調校時打開，之後關掉；關閉時兩個欄位回報 NaN。
- `initial_pose_estimation.yaw_weight_sigma`（`30.0`，度）：初始化偏向初始航向的強度。
- `batch.*`（`enabled: false`）：把數次掃描排入佇列以進行 GPU 平行對位。

## 不可調校的設定

這些要量測，而不是搜尋；為了補償其中之一而調出的參數，在其他每個地方都會是錯的。

- 感測器外參，位於 `sensor_kit_calibration.yaml`
- 輪徑與編碼器計數
- IMU 座標系及其軸向約定
- 地圖本身

## 常見陷阱

- **未校正的安裝旋轉。** NDT 會把感測器擺對，但每一幀的航向都偏掉安裝誤差，而這樣的匹配能通過每一項分數檢查。此時直線路段上航向與對地航跡角相差一個常數，且 `initial_to_result_distance` 只在行進時偏高。對全是零的 `sensor_kit_calibration.yaml` 要懷疑。
- **相鄰影格統計會藏住緩慢漂移**：10 秒內 30° 的 yaw 誤差，每幀只有 0.3°。要把絕對量對時間畫出來，並與獨立參照並排。
- **轉彎中的對地航跡角**會落後航向，製造出不存在的偏差；只在 |yaw rate| < 2 deg/s 處比較。
- **共用的 GPU** 曾讓 CUDA NDT 每次掃描從幾毫秒變成 67-83 ms，迭代次數與 NVTL 卻不變；迭代次數不變的時間退化，指向演算法之外。以 `nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv` 檢查。
- **消費級 GNSS 不是真值。** 沒有 RTK 時，COSS 的定位解散布約 20 m：信任 `/sensing/gnss/pose` 之前，檢查 `nav_sat_fix.status` 與 RTCM 是否流動。
- **錄製檔會把感測器誤差烙進去。** 任何參數都無法消除 `/vehicle/status/velocity_status` 中的輪速尺度誤差；修正要在車上做。
- **地圖的遠場比近場差**，最後地圖就結束了（在 COSS 地圖上約 60 m）。放寬 crop box 之前，先以 `mapcheck/map_coverage.py` 與 `map_agreement.py` 量測地圖是否值得；見[定位診斷](./localization-diagnostics.md)。

## 檢查清單

在調任何東西之前：

- [ ] 重播能從頭跑到尾並記錄診斷資料
- [ ] 初始姿態刻意設定，每次執行都相同
- [ ] Release 建置：用 `just build`，而不是手寫、少了 `--cargo-args --release` 的 colcon
- [ ] `check_ndt_activated.py` 離開碼為 0
- [ ] IMU 主題有在發佈，且 `imu_corrector` 的 log 乾淨
- [ ] twist 有在發佈，且 EKF 位移在一段行駛中與現實相符
- [ ] 每個感測器 TF 都能從 `base_link` 解析
- [ ] 參數從執行中的節點讀回，而不是從你編輯的檔案
- [ ] 在把 GNSS 用於任何用途之前先確立其品質
- [ ] 若要相信任何時間數字，GPU 沒有與其他行程共用

## 相關頁面

- [定位診斷](./localization-diagnostics.md)：本頁提到的每個腳本
- [記錄重播模擬](../tutorial/03-logging-simulation.md)：本頁所調校的重播
- 本頁背後的量測結果：
  [`docs/reports/cuda-ndt-coss-replay.md`]([[ autosdv_src ]]/docs/reports/cuda-ndt-coss-replay.md)
  與
  [`docs/reports/localization-open-questions.md`]([[ autosdv_src ]]/docs/reports/localization-open-questions.md)
