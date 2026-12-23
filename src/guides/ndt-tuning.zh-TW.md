<!--
Translation Metadata:
- Source file: ndt-tuning.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# NDT 調校

NDT 是 `pose_source:=ndt` 與 `pose_source:=cuda_ndt` 背後的掃描匹配器，把姿態先驗、LiDAR 掃描與點雲地圖轉成修正後的姿態。當那個姿態錯了，本頁依序說明該檢查哪裡；通常 NDT 裡沒有東西需要改。

## 上游失敗

匹配器位於一條鏈的末端（TF、IMU、twist、EKF、點雲前處理、地圖），鏈上較早的環節*安靜地*壞掉時，它會*大聲地*失敗，所以責任都算到它頭上。

促成本頁的那次失敗看起來像調校問題：NDT 分數很差、拒絕多數影格，最後停止發佈。原因是 logging simulation 中缺少 IMU 的轉換，所以 EKF 從未推進，NDT 每一幀拿到的都是同一個過期的先驗。若去調解析度、門檻或 crop box 來補償，TF 修好後系統只會更糟。因此：**先證明整條鏈，再調匹配器**，即以下的順序。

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

`just coss download-rosbag` 會取得尚未下載的錄製檔（下載約 1.6 GB，解開後 2.8 GB）。有三件容易略過的事讓多次執行可以比較：

- **刻意設定初始姿態**，不要交給 GNSS：在這份錄製檔上，GNSS 自動初始化每次落點相差約 5 m，這個散布看起來像參數差異。擷取一次姿態再重放；見[定位診斷](./localization-diagnostics.md#自動姿態種子)。
- **關掉你不在研究的東西。** `launch_perception:=false` 移除 TensorRT 引擎編譯及其 GPU 爭用。
- **用 release 建置。** `-DCMAKE_BUILD_TYPE=Release` 到不了 `cuda_ndt_matcher` 這類 Rust 套件；`just build` 為此加上 `--cargo-args --release`。debug 版匹配器大約慢一個數量級並會丟掉掃描，看起來像調校問題，但不是。

!!! note "這些命令需要已建置的工作空間與那份錄製檔"

    撰寫本頁時並未實際執行它們。以下的參數名稱、預設值與檔案路徑*確實*是從程式樹讀出來的。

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

要看的是已啟用，而不只是還活著：`ndt_scan_matcher` 的 `is_activated_` 閂鎖只由 trigger service 設定，若初始化先丟出例外，NDT 就會一直關閉且不會重試。EKF 繼續推算，所以 `/localization/kinematic_state` 照樣以 40 Hz 運行，車輛也照樣在地圖上移動：看不出任何問題。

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
```

這裡出現零頻率的主題或無法解析的 TF，就是 bug。也要讀*其他*節點的 log（`play_log/latest/node/*/err`）：COSS 那次失敗表現為沒人在看的 `imu_corrector` 印出數千行 `Please publish TF base_link to zedxm_imu_link`，而 `ndt_scan_matcher` 只回報分數偏低。

先驗的兩個輸入訊號有自己的檢查，涵蓋軸向或正負號錯誤、尺度誤差，以及缺口或發佈率下陷：

```bash
python3 scripts/testing/localization/check_imu_velocity.py
```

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

每次執行只改一個變數。兩個原因互相混淆時，一個 2x2 只多花兩次執行就能定案：在這張地圖上，把解析度與裁切範圍交叉之後，推翻了單看任一項所得的結論。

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

`initial_to_result_distance` 是資訊量最大的單一數字，要依運動狀態拆開看：停車時接近零、行進時大得多，代表問題在預測路徑（twist 尺度、IMU 或某個外參），而不在匹配器。在 COSS 錄製檔上是行進 0.819 m 對停車 0.024 m；修正輪速尺度與 LiDAR 安裝 yaw 後，行進值降到 0.049 m，沒有動任何 NDT 參數。

## NVTL 作為收斂門檻

當 `nearest_voxel_transformation_likelihood` 通過 `converged_param_nearest_voxel_transformation_likelihood` 時才發佈該影格。它是*門檻*而非準確度指標，最大化它會把答案反過來：

- **它隨 `ndt.resolution` 放大。** 較粗的體素抬高 NVTL 而降低準確度：在這張地圖上，解析度 4.0 的分數明顯高於 2.0，每幀位置散布卻是五倍。
- **誠實但不完美的遠距回波會拉低平均值卻改善姿態。** 放寬 crop box 使 NVTL 下降，同時讓 yaw 誤差減半。

請改用位置散布、yaw 步進、`initial_to_result_distance` 與發佈連續性來排序。

**NVTL 偏低代表先驗不好的機率，至少與匹配器不好一樣高**，所以先往上游看。這個失敗會自我強化（影格被拒、先驗更舊、分數更低），表現為已發佈姿態率的斷崖。

**絕對分數只在同一個建置內可比。** NVTL 不是物理量：它取決於解析度、點數，以及計分程式是否正確。本專案 CUDA 匹配器的兩個缺陷曾讓它虛高約 1.45 倍，直到 2026 年 8 月修正，所以在那之前記錄的門檻是另一個尺度。**從你正在跑的那個建置的分數分布重新推導門檻**；絕不要跨版本、地圖、解析度或降採樣點數沿用。

## 調校參數

| 參數 | 什麼時候動它 | 不要拿它來 |
|---|---|---|
| `ndt.resolution` | 地圖的點密度真的改變了 | 換取 NVTL 餘裕 |
| `converged_param_nearest_voxel_transformation_likelihood` | 你已重新量測*這個*建置的分數分布 | 掩蓋先驗不良的症狀 |
| crop box `min/max_x`、`min/max_y` | 地圖遠場經量測是好的，且 yaw 約束不足 | 補償被縮放錯的 twist |
| `random_downsample_filter.sample_num` | `exe_time_ms` 有餘裕，或沒有 | 修正準確度問題 |
| `ndt.max_iterations` | `exe_time_ms` 在掃描週期內還有寬裕空間 | 修正因先驗過期造成的不收斂 |
| `initial_pose_estimation.particles_num` | 蒙地卡羅初始化不可靠 | 改善追蹤 |

### 預設值

讀自那兩個參數檔，2026-09-21。不同之處是刻意的；CUDA 檔案在每個數值旁的註解中附上量測資料。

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

    在 COSS 地圖上，本儲存庫的量測顯示解析度 2.0 在每一項姿態品質指標上都勝過 4.0，而 NVTL 分數反而*較低*。`cuda_ndt` 隨附 2.0；內建的 `ndt` 路徑仍隨附 4.0，但它的 crop box 註解記錄的量測是在 2.0 下做的。在 `ndt` 路徑上調校時，請先試 2.0：程式樹中沒有任何資訊表示這個差異是刻意的 CPU 對 GPU 取捨。

`cuda_ndt` 有四個 CPU 路徑沒有的參數：

- `ndt.use_line_search`（`true`）：批次平行線搜尋，可減少約四分之一的迭代次數。
- `score_estimation.compute_before_scores`（`false`）：也在初始姿態上計分，填入兩個沒有其他東西消費的診斷欄位；在 AGX Orin 上約花 28 ms，對位本身是 32 ms。調校時打開以觀察 NDT 把姿態搬了多遠，之後關掉。關閉時兩個欄位回報 NaN 而非 0.0，所以被停用的分數不會被誤讀成零。
- `initial_pose_estimation.yaw_weight_sigma`（`30.0`，度）：初始化偏向初始航向的強度。
- `batch.*`（`enabled: false`）：把數次掃描排入佇列以進行 GPU 平行對位。

### `max_iterations`

這個失敗看起來像成功。AutoSDV 曾隨附 `max_iterations: 15`，對上 Autoware 的 30，而 `pose_source:=ndt` 在 COSS 錄製檔上完全沒有發佈姿態。Autoware 的匹配器把達到上限的影格視為**未收斂**並丟棄，所以沒有任何東西到達 `/localization/pose_estimator/pose_with_covariance`：

```
The number of iterations has reached its upper limit.
The number of iterations: 15, Limit: 15.
```

系統透過 EKF *看起來*仍定位正常；線索是 `/localization/kinematic_state` 有數千筆訊息，而姿態估計器的主題是零。還原成 30 也*更快*：匹配器在最初幾幀之後約四次迭代就收斂，而過低的上限從未讓那幾幀通過。現在兩邊都是 30；量測比較：[儲存庫的調校指南]([[ autosdv_src ]]/docs/guides/ndt-tuning.md#incident-a-max_iterations-cap-that-published-nothing)。

## 不可調校的設定

這些要量測，而不是搜尋；為了補償其中之一而調出的參數，在其他每個地方都會是錯的。

- 感測器外參，位於 `sensor_kit_calibration.yaml`
- 輪徑與編碼器計數
- IMU 座標系及其軸向約定
- 地圖本身

## 常見陷阱

**未校正的安裝旋轉。** 若 LiDAR 相對 `base_link` 有 yaw 偏轉而校正檔寫 0，NDT 會把*感測器*擺對，但航向會恆定地偏掉安裝誤差，而良好的匹配能通過每一項分數檢查。症狀：直線路段上航向與對地航跡角相差一個常數、yaw 的*變化*與陀螺儀一致，而 `initial_to_result_distance` 行進時偏高、靜止時正常。及早檢查 `sensor_kit_calibration.yaml`；對全是零的檔案要懷疑。

**相鄰影格統計會藏住緩慢漂移。** 10 秒內累積 30 度的 yaw 誤差，每幀只有 0.3 度，在任何「步進 p95」指標中都很健康。要把絕對量對時間畫出來，並與獨立參照並排。

**轉彎中的對地航跡角。** 拿航向與行進方向比較可以抓到 yaw 偏移，但有限弦長在曲線中會落後瞬時航向，製造出不存在的偏差。請限制在大約 |yaw rate| < 2 deg/s；在 COSS 錄製檔上，這讓混淆的 -11.5 度變成乾淨的 -12.66 度。

**共用的 GPU。** CUDA NDT 在整場調查中每次掃描量到 67-83 ms，而不是幾毫秒：另一個行程佔住了 32 GB 顯示卡中的 26 GB。迭代次數與 NVTL 不變，因為爭用付出的是時間而非收斂；迭代次數不變的時間退化，指向演算法之外。

```bash
nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv
```

**把消費級 GNSS 當成真值。** 信任 `/sensing/gnss/pose` 之前，檢查 `nav_sat_fix.status` 與 RTCM 是否流動。COSS 的定位是 `status: 0` 且沒有 NTRIP：水平散布約 20 m、高度差了數十公尺，且與行進方向不一致。當作粗略的初始化種子可以，當參照毫無用處。

**錄製檔會把感測器誤差烙進去。** 任何參數都無法消除 `/vehicle/status/velocity_status` 中的輪速尺度誤差；縮放過的副本可以測試假設，修正要在車上做。COSS 錄製檔中的 `steering_status` 也恆為零：這台車沒有轉向角感測器。

**地圖的遠場比近場差。** 掃描對地圖的殘差隨距離增長，最後地圖就結束了：在 COSS 地圖上約 60 m，超過之後幾乎沒有回波落在已建圖的網格上。放寬 crop box 之前，先量測地圖是否值得：

```bash
python3 scripts/testing/localization/mapcheck/map_coverage.py --run <run_dir>
python3 scripts/testing/localization/mapcheck/map_agreement.py --run <run_dir>
```

要分辨變形的地圖與會動的植被，比較同一個地圖網格從多個車輛姿態看過去的殘差：跨觀測者一致代表地圖在那裡位移，隨機則代表樹葉。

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

每次執行要記錄：

- [ ] 已發佈姿態數、對位影格數，以及最糟的發佈間隔
- [ ] `initial_to_result_distance`，拆成停車與行進
- [ ] 每幀位置散布與 yaw 步進
- [ ] NVTL 僅作為門檻檢查，連同它高於門檻的餘裕
- [ ] 迭代次數與 `exe_time_ms`，對照掃描週期

相信之前先驗證：

- [ ] yaw 變化對積分陀螺儀，依時間分桶
- [ ] 航向對對地航跡角，僅限直線路段
- [ ] 行駛距離對輪速里程、也對地圖
- [ ] 每次執行只改一個變數，或把混淆的那一對做完整交叉

## 相關頁面

- [定位診斷](./localization-diagnostics.md)：本頁提到的每個腳本，以及它各自回答的問題
- [定位方法](./localization-methods.md)：在 `ndt`、`cuda_ndt` 與 `mcl` 之間選擇
- [地圖](./maps.md)：每種方法需要什麼，以及如何建立
- [記錄重播模擬](../tutorial/03-logging-simulation.md)：本頁所調校的重播，從頭講起
- 本頁背後的量測結果：
  [`docs/reports/cuda-ndt-coss-replay.md`]([[ autosdv_src ]]/docs/reports/cuda-ndt-coss-replay.md)
  與
  [`docs/reports/localization-open-questions.md`]([[ autosdv_src ]]/docs/reports/localization-open-questions.md)
