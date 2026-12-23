<!--
Translation Metadata:
- Source file: settings.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 設定的解析順序

節點所使用的參數，會從命令列或某個檔案出發，經過數個啟動檔，最後才由節點讀取。本頁說明 AutoSDV 中的這條路徑、可以更改設定的各個地方、以哪一個為準，以及如何證明節點載入了哪個值。啟動檔的配置方式見[啟動檔與設定](../../concepts/launch-files.md)。

## 啟動樹

`just launch` 會啟動 [`src/launcher/autosdv_launch/launch/autosdv.launch.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/launch/autosdv.launch.yaml)。它的 include 樹如下：

```
autosdv.launch.yaml
├─ individual_params/config/$(vehicle_id)/autosdv.preset.yaml     the car's defaults
├─ config/localization/preset/$(localization_preset)_preset.yaml  default "default"
├─ config/perception/preset/$(perception_preset)_preset.yaml      default "lidar_only"
├─ launch/autoware.launch.xml                                     Autoware, composed by AutoSDV
│   ├─ tier4_vehicle_launch vehicle.launch.xml                    vehicle interface
│   └─ launch/components/
│       ├─ tier4_system_component.launch.xml                      diagnostics, MRM
│       ├─ tier4_map_component.launch.xml                         lanelet2 + point-cloud map
│       ├─ tier4_sensing_component.launch.xml                     sensors, preprocessing
│       ├─ tier4_localization_component.launch.xml                NDT / CUDA NDT / MCL, EKF
│       ├─ tier4_perception_component.launch.xml                  detection, tracking, occupancy grid
│       ├─ tier4_planning_component.launch.xml                    behaviour + motion planning
│       ├─ tier4_control_component.launch.xml                     MPC, PID, AEB, validators
│       └─ tier4_autoware_api_component.launch.xml                the AD API (/api/...)
├─ autosdv_speed_limit node                                       overall speed cap (use_speed_limit)
└─ autosdv_system_monitor                                         web monitor (launch_system_monitor)
```

除非指名了套件，否則路徑都相對於 [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch)。`components/` 中的檔案決定每個 Autoware 模組讀取哪個參數檔。

## `autoware_launch` 的 fork

`autosdv_launch` 是 Autoware 1.5.0 的 `autoware_launch` 的 fork。它的 `config/` 與 `launch/` 在相同的子路徑上保有每一個上游檔案，所以堆疊從不讀取 `/opt/autoware/1.5.0/share/autoware_launch`；當 Autoware 文件的某一頁提到 `autoware_launch/config/` 之下的檔案時，要編輯的就是 [`src/launcher/autosdv_launch/config/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config) 之下的同名檔案。

| 檔案種類 | 如何辨認 |
|---|---|
| 未修改 | 與安裝的檔案逐位元組相同 |
| 由 AutoSDV 修改 | 第一行寫明上游檔案，以及改了什麼 |
| AutoSDV 專有 | 上游在該路徑沒有檔案，例如 `config/localization/indoor/` |

`scripts/launch/diff-autoware-launch.sh --check-headers` 會列出各種檔案。當缺少某個上游檔案，或某個修改過的檔案沒有這樣的第一行時，它會失敗。

!!! note "兩組相似的名稱"
    `launch/logging_simulator.launch.yaml` 是 AutoSDV 的重播啟動檔；`launch/logging_simulator.launch.xml` 則是 Autoware 那一份的複本。車上的啟動檔是 `autosdv.launch.yaml`；`autoware.launch.xml` 是它所引入的檔案。

## 設定層級

找出第一個能到達你的參數的列，並在那裡更改它。

| 層級 | 例子 | 如何更改 |
|---|---|---|
| **1.** 啟動參數 | `pose_source:=ndt`、`perception_preset:=lidar_only`、`use_speed_limit:=false` | 在 `just launch` 的命令列上 |
| **2.** 參數檔的引數 | `ndt_param_file`、`cuda_ndt_param_file`、`ndt_voxel_grid_param_file`、`pointcloud_map_filter_param_path`、`speed_limit_config` | 寫一個你自己的 YAML 檔，並傳入它的路徑 |
| **3.** RC 規劃檔 | `velocity_smoother.param.yaml`、`goal_planner.param.yaml`（[七個檔案](#rc-規劃檔)） | 在 `autosdv_vehicle_description/config/planning/` 中編輯它 |
| **4.** 其他任何 Autoware 參數檔 | `obstacle_stop.param.yaml`、`mpc.param.yaml` | 在 `src/launcher/autosdv_launch/config/` 中編輯它（[步驟](#參數檔編輯)） |

另有兩個地方，各自只存放一種數值：

- **各車數值：**`vehicle_id:=car_b` 選定 [`src/param/autoware_individual_params/individual_params/config/car_b/`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config/car_b)：校正、致動器的 PWM 點、速度控制器與預設組態。只有在有量測依據、且是該車特有的理由時才更改它。
- **車輛幾何：**`autosdv_vehicle_description/config/` 中的 `vehicle_info.param.yaml`，由規劃、控制與致動器讀取。

### 優先順序

參數採用它最先得到的值，順序如下：

1. 命令列；
2. 該車的預設組態 `autosdv.preset.yaml`（`sensor_suite`、`use_gnss`、`vehicle_model`、`sensor_model`）；
3. 定位或感知的預設組態；
4. `autosdv.launch.yaml` 中的預設值。

所以 `localization_preset:=indoor` 會選定室內的 NDT 檔案，而同一個命令列上的 `ndt_param_file:=` 仍會取代其中一個。

## RC 規劃檔

Autoware 的規劃數值是依全尺寸車輛設定的。1/10 比例的車需要更改的七個檔案位於 [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/planning/`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/planning)，子路徑與它們在 `autosdv_launch/config/planning/` 中的相同：

| 檔案 | AutoSDV 改了什麼 |
|---|---|
| `mission_planner.param.yaml` | 抵達的越界距離由 2.0 改為 0.2 m，這樣起點正後方的目標才不會立刻被判定為已抵達 |
| `behavior_path_planner.param.yaml` | 路徑間隔由 2.0 改為 0.5 m；車後方的路徑長度由 5.0 改為 0.2 m |
| `goal_planner.param.yaml` | 關閉需要倒車的停車動作 |
| `start_planner.param.yaml` | 關閉需要倒車的起步動作，而且這個模組本身不會啟動 |
| `path_optimizer.param.yaml` | 路徑被判定在可行駛區域之外時不停車 |
| `velocity_smoother.param.yaml` | 遠處的重新取樣間隔由 4.0 改為 0.5 m |
| `trajectory_checker.param.yaml` | 曲率限制由 1.0 改為 1.2，配合車輛 0.88 m 的迴轉半徑 |

每一行修改都標有 `AutoSDV rc:`，而該資料夾的 [`README.md`]([[ autosdv_src ]]/README.md) 說明每一項的理由。

**由車輛模型選定它們。**對這七個檔案中的每一個，如果套件 `<vehicle_model>_description` 有該檔案，規劃組件就採用它，否則採用 `autosdv_launch/config/` 中的那一個：

| `vehicle_model` | 使用者 | 規劃檔 |
|---|---|---|
| `autosdv_vehicle`（預設） | 各車、兩種模擬器、記錄重播模擬 | 七個 RC 檔案，其餘用 `autosdv_launch/config/` |
| `sample_vehicle` | 只在你傳入它時，例如搭配 Autoware 的範例錄製 | 只有 Autoware 的數值 |

!!! warning "不會被讀取的那一份"
    `autosdv_launch/config/planning/` 也有這七個檔案，內容是 Autoware 的數值。使用 `vehicle_model:=autosdv_vehicle` 時，編輯那幾份不會改變任何東西。

**控制沒有 RC 檔案。**`autosdv_launch/config/control/` 中的 MPC、緊急煞車、控制驗證器與車道偏離檔案，保有 Autoware 的數值。只有一個控制檔案有修改：`trajectory_follower/longitudinal/pid.param.yaml`，其中關閉了 `enable_keep_stopped_until_steer_convergence`，因為車上沒有可供收斂的轉向感測器。

AutoSDV 的 [`docs/guides/planning-rc-tuning.md`]([[ autosdv_src ]]/docs/guides/planning-rc-tuning.md) 列出在室內最常讓車停下或變慢的參數，以及每一個所在的檔案。

## 追蹤範例：`ndt_param_file`

使用 `localization_preset:=indoor pose_source:=ndt` 時，NDT 的參數檔經過以下路徑：

1. `config/localization/preset/indoor_preset.yaml` 把 `ndt_param_file` 設為 `config/localization/indoor/ndt_scan_matcher_builtin.param.yaml`。
2. `autosdv.launch.yaml` 把它轉送給 `autoware.launch.xml`。
3. `autoware.launch.xml` 把它轉送給 `components/tier4_localization_component.launch.xml`。
4. 該組件把它當作 `ndt_scan_matcher/ndt_scan_matcher_param_path`，傳給 `tier4_localization_launch`（AutoSDV 的 fork，位於 [`src/localization/tier4_localization_launch/`](https://github.com/NEWSLabNTU/tier4_localization_launch/tree/42317426ec2721235897c432ab92d5da8bda0de2)）的 `localization.launch.xml`。
5. 其中的 `launch/pose_twist_estimator/ndt_scan_matcher.launch.xml` 把它以 `param_file` 交給 Autoware 的 `autoware_ndt_scan_matcher` 啟動檔。
6. 節點 `/localization/pose_estimator/ndt_scan_matcher` 載入它。

室內預設組態還會設定 `ndt_voxel_grid_param_file` 與 `pointcloud_map_filter_param_path`，而 `autosdv.launch.yaml` 並不轉送它們。它們仍然有效：啟動參數對每一個宣告了同名參數的巢狀啟動檔都可見，除非中間的某個 include 明確設定了它。同一條規則有兩個後果：

!!! warning "參數默默失效的兩種情況"
    - **不認識的名稱會被接受，而且沒有任何提示。**`ndt_param_fiel:=...`（拼錯）不會產生錯誤或警告；它會使用預設值。
    - **由 include 明確設定的參數，無法從命令列覆寫。**`tier4_planning_component.launch.xml` 在引入 `planning.launch.xml` 時設定了每個規劃模組的參數路徑，所以在命令列上加上 `behavior_path_planner_static_obstacle_avoidance_module_param_path:=...` 不會改變任何東西。

絕對不要假設參數已經生效。請檢查它。

## 已載入參數的檢視

**執行之前：`play_launch dump`。**它會解析整棵啟動樹而不啟動任何東西，並寫出每個節點與它的參數：

```bash
play_launch dump -o tmp/dump.yaml launch autosdv_launch autosdv.launch.yaml \
    vehicle_id:=car_b map_path:=$PWD/data/COSS-map-planning \
    localization_preset:=indoor pose_source:=ndt use_ntrip:=false rviz:=false

node=/localization/pose_estimator/ndt_scan_matcher
sed -n "\#^    $node:#,\#^    /#p" tmp/dump.yaml | grep required_distance
```

請傳入你自己那次啟動的參數，並把 `node` 設為完整的節點名稱。`sed` 那一行只印出該節點的條目。不要搜尋整個檔案：它也會重複你輸入的每個啟動參數，包括拼錯而沒有到達任何節點的那些。在修改前後各做一次 dump，再對兩個檔案執行 `diff`，就能看出到底變了什麼。

**執行期間。**`play_launch` 會為每次執行寫出一份日誌，最新的是 `play_log/latest/`。對每個節點，`play_log/latest/node/<node_name>/` 內有 `cmdline`（確切的指令，以及它的 `--params-file` 參數）、`params_files/`、`out` 與 `err`。或者直接詢問執行中的節點：

```bash
ros2 param get /localization/pose_estimator/ndt_scan_matcher \
    score_estimation.converged_param_nearest_voxel_transformation_likelihood
ros2 param dump /localization/pose_estimator/ndt_scan_matcher > tmp/ndt_params.yaml
```

參數在節點啟動時讀取：編輯參數檔之後，請重新啟動堆疊。唯一的例外是整體速限 [`src/planning/autosdv_speed_limit/config/speed_limit.yaml`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config/speed_limit.yaml)，它會在儲存後一秒內重新讀取。

## 參數檔編輯

### `autosdv_launch` 中的檔案

例子：靜態避障模組，它是[避障](planning-recipes.md#避障)所需要的。

1. 在原處編輯檔案：

    ```text
    src/launcher/autosdv_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml
    ```

2. 如果該檔案到目前為止都沒有修改過，請以這種格式加上第一行，寫明檔案完整的子路徑，以及你改了什麼：

    ```yaml
    # autoware_launch config/planning/<sub-path>/static_obstacle_avoidance.param.yaml (1.5.0), AutoSDV: margins for 1 m lanes
    ```

3. 檢查檔頭：

    ```bash
    scripts/launch/diff-autoware-launch.sh --check-headers
    ```

4. 重新啟動堆疊。有了 `--symlink-install`，既有的檔案不需要重新建置。

這項編輯適用於每一種車輛模型。

### 車輛描述中的檔案

直接編輯七個[RC 規劃檔](#rc-規劃檔)之一，並在該行標上 `AutoSDV rc:`。該資料夾屬於子模組 [`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a)，所以在記錄它的新釘選之前，先推送子模組：[子模組推送順序](index.md#子模組推送順序)。

若要讓另一個規劃檔成為車輛專屬：

1. 把它從 `autosdv_launch/config/planning/` 複製到 `autosdv_vehicle_description/config/planning/` 之下的相同子路徑，並編輯複本。
2. 在 `tier4_planning_component.launch.xml` 中，加入一個對 `launch/vehicle_param.launch.py` 的 include，帶上新的變數名稱與該檔案的子路徑，並把那個變數用作該模組的 `*_param_path` 值。組件檔案開頭的七個既有檔案就是範本。
3. 重新建置一次，因為複本是新檔案：`just build`。
4. 以 dump 確認節點載入的是複製過來的數值。

### Autoware 升級與這個 fork

Autoware 升級之後，請對新的安裝執行[`autoware_launch` 的 fork](#autoware_launch-的-fork)中的腳本。把新的上游檔案複製進來，並把每個修改過的檔案的修改重新套用到新的上游版本；它的第一行說明了修改是什麼。RC 規劃檔必須手動比對。
