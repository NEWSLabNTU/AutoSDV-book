<!--
Translation Metadata:
- Source file: on-the-vehicle.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 在車上執行

在車上啟動 AutoSDV 的指令及其參數。引導式的第一次啟動請依照[感測器啟動](../tutorial/08-bring-up-sensors.md)與[車輛致動與速度控制](../tutorial/09-drive-the-vehicle.md)進行。

## 啟動指令

```bash
just launch vehicle_id:=my_car
just launch "vehicle_id:=my_car pose_source:=ndt launch_perception:=false"
```

`vehicle_id` 是必填的且沒有預設值，因為各車的停止 PWM 不同。多個參數要放進 **單一個加引號的字串**；recipe 會拒絕 `ARGS=` 前綴。它會載入環境並執行：

```bash
play_launch launch --web-addr 0.0.0.0:8081 autosdv_launch autosdv.launch.yaml [ARGS]
```

當 `$DISPLAY` 未設定時，它會加上 `rviz:=false`。網頁介面位於連接埠 8081，可從網路上連線。`play_launch` 接受與 `ros2 launch` 相同的參數；參閱 [play_launch](../tutorial/06-play-launch.md)。

## 車輛實例

`vehicle_id` 指的是 `individual_params` 套件（[`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config)）中的一個資料夾 `individual_params/config/<vehicle_id>/`。這個資料夾存放在某一台實體車上量測到的數值：

| 檔案 | 內容 |
|------|----------|
| `autosdv_vehicle/actuator.param.yaml` | ESC 空檔（停止）與煞車 PWM、伺服的中心與兩端、轉向比 |
| `autosdv_vehicle/speed_controller.param.yaml` | 該車對速度控制器的調校；調校前是空的 |
| `autosdv_sensor_kit/` | 感測器校正（`sensor_kit_calibration.yaml`）與 IMU 偏差（`imu_corrector.param.yaml`） |
| `autosdv.preset.yaml` | `sensor_model`、`vehicle_model`、`sensor_suite` 與 `use_gnss` 的預設值 |

儲存庫附有我們自己車輛的範例實例，以及 `sim`，也就是模擬的標稱車（`actuator.yaml` 的標稱值，絕不是實體車）。要加入你的車，把 `sim` 複製成新的名稱、編輯其中的檔案，再重新建置這個套件：

```bash
cd src/param/autoware_individual_params/individual_params/config
cp -r sim my_car
# 編輯 my_car/autosdv.preset.yaml、my_car/autosdv_vehicle/actuator.param.yaml 等
cd -
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-select individual_params     # 或：just build
```

接受 `--vehicle-id` 的工具讀取同樣的資料夾，所以新的實例不需要另外登記；PWM 與校正工具（`keyboard_pwm_control.py`、轉向與馬達的擬合）會在 `--help` 中列出這些資料夾，並拒絕未知的名稱。其他車隊把自己的車放在自己的 `individual_params` 套件中（同樣的套件名稱、自己的儲存庫），而不是放進我們的。

## 參數語法

- `name:=value`，順序不拘；布林值是小寫的 `true` 與 `false`。
- 空的預設值（`""`）表示「使用感測器組合的值」。
- 拼錯的參數會被默默接受，並採用預設值。

在不啟動任何節點的情況下解析一組參數：

```bash
play_launch resolve autosdv_launch autosdv.launch.yaml \
  vehicle_id:=my_car pose_source:=mcl -o ./tmp/resolved.yaml
```

多個檔案定義同一項設定時以哪個為準：[設定的解析順序](../guides/customizing/settings.md)。

## 啟動參數

預設值取自 [`src/launcher/autosdv_launch/launch/autosdv.launch.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/launch/autosdv.launch.yaml)。

### 選擇車輛

| 參數 | 預設值 | 意義 |
|----------|---------|---------|
| `vehicle_id` | *（必填）* | 該車在 [`individual_params/config/`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d/individual_params/config) 中的資料夾；參閱[車輛實例](#車輛實例) |
| `vehicle_model` | `autosdv_vehicle` | 車輛描述套件的前綴；也決定規劃的數值（`autosdv_vehicle` 帶有小型車的數值） |
| `sensor_model` | `autosdv_sensor_kit` | 感測器套件描述套件的前綴 |

該車的 `autosdv.preset.yaml` 設定 `sensor_model`、`vehicle_model`、`sensor_suite` 與 `use_gnss` 的預設值；命令列會覆寫它。

### 選擇感測器

| 參數 | 預設值 | 可用值 |
|----------|---------|--------|
| `sensor_suite` | 該車的預設組態 | 參閱[感測器組合](../guides/sensor-integration/using-sensors.md#感測器組合) |
| `lidar_model` | `""`（感測器組合） | `robin-w`、`vlp16`、`vlp32c`、`cube1` |
| `camera_model` | `""`（感測器組合） | `zedxm`、`usb`、`none` |
| `imu_source` | `""`（感測器組合） | `zed`；參閱 [IMU 感測器](../guides/sensor-integration/imu.md) |
| `gnss_receiver` | `""`（感測器組合） | `ublox`、`septentrio`、`garmin` |
| `use_gnss` | 該車的預設組態（所附的每個實例都是 `false`） | `true`、`false` |
| `use_ntrip` | `true` | 取得 RTK 修正資料的 NTRIP 用戶端；只在 GNSS 開啟且使用 `ublox` 時執行 |
| `enable_zed_object_detection` | `""`（感測器組合） | `true`、`false` |

### 選擇定位方法

| 參數 | 預設值 | 意義 |
|----------|---------|---------|
| `pose_source` | `cuda_ndt` | `cuda_ndt`、`ndt` 或 `mcl`；參閱[定位方法](../guides/localization-methods.md) |
| `pose_source_package` | `auto` | 由 `pose_source` 推導；只在接入第三方估測器時設定 |
| `ndt_param_file` | `config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml` | `pose_source:=ndt` 的參數 |
| `cuda_ndt_param_file` | `""`（匹配器的 `cuda_scan_matcher.param.yaml`） | `pose_source:=cuda_ndt` 的參數；Autoware 格式的 NDT 檔案也可以用 |
| `localization_preset` | `default` | `default`、`eagleye` 或 `indoor`；參閱[預設組態](../guides/presets.md#定位預設組態) |
| `use_mapless_mode` | `false` | 在沒有地圖或定位的情況下運作 |
| `map_path` | [`./data/COSS-map-planning`]([[ autosdv_src ]]/data/COSS-map-planning) | 地圖目錄 |
| `occupancy_grid_file` | `occupancy_grid.yaml` | `map_path` 中的網格檔名（僅 `mcl`） |
| `mcl_random_seed` | `-1` | 粒子濾波器的亂數種子；`-1` 表示不具確定性（僅 `mcl`） |
| `input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | 供應 `ndt` 與 `cuda_ndt` 的點雲 |
| `adapi_initialize_by_board` | `false` | RViz 的 *Initialize with GNSS* 按鈕會執行標記板姿態初始化器（需另外啟動） |

### 選擇感知設定

| 參數 | 預設值 | 意義 |
|----------|---------|---------|
| `perception_preset` | `lidar_only` | `lidar_only`、`camera_lidar_fusion` 或 `minimal`；它設定的參數參閱[預設組態](../guides/presets.md#感知預設組態) |
| `launch_perception` | `true` | `false` 不載入任何模型，並發佈空的物件清單 |
| `perception_input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | 供應地面與障礙物分割的點雲 |
| `data_path` | `$AUTOSDV_DATA_PATH`，否則為 `./data/autoware_data` | Autoware 的模型目錄；必須可寫入，TensorRT 才能快取它的引擎 |

### 選擇規劃與控制設定

| 參數 | 預設值 | 意義 |
|----------|---------|---------|
| `use_speed_limit` | `true` | 把速度限制在 `speed_limit_config` 的值以內 |
| `speed_limit_config` | `autosdv_speed_limit` 的 `config/speed_limit.yaml` | 含有 `max_speed_kmh` 的 YAML：出廠設定為 3 km/h，最高 10；存檔後一秒內會重新讀取 |

`use_speed_limit:=false` 之後只剩地圖的 lanelet 速限。沒有任何參數用來選擇規劃與控制的數值：規劃檔案來自 `autosdv_vehicle_description/config/planning/`，其餘來自 `autosdv_launch/config/`；參閱[啟動檔與設定](../concepts/launch-files.md)。

### 點雲後端

`pointcloud_backend`（感測）與 `localization_pointcloud_backend`（NDT 輸入鏈）預設皆為 `cpu`，可設為 `cuda`；參閱[前處理鏈](../guides/sensor-integration/lidar.md#前處理鏈)。

### 模組開關

每一項都預設為 `true`。

| 參數 | 模組 |
|----------|--------|
| `launch_vehicle` | 車輛介面與機器人描述（`/tf_static`） |
| `launch_system` | 系統監控與 MRM |
| `launch_map` | 地圖載入 |
| `launch_sensing` | 感測 |
| `launch_sensing_driver` | 只有感測器驅動程式，保留感測的其餘部分 |
| `launch_localization` | 定位 |
| `launch_perception` | 感知 |
| `launch_planning` | 規劃 |
| `launch_control` | 控制 |
| `launch_api` | Autoware AD API 轉接器 |
| `launch_shared_pointcloud_container` | 共用的 `pointcloud_container` |
| `launch_empty_objects_publisher` | 感知關閉時所發佈的空物件清單 |
| `launch_system_monitor` | AutoSDV 系統監控器（在 Jetson 上最多佔用一個核心的 25 %） |

### 其他參數

| 參數 | 預設值 | 意義 |
|----------|---------|---------|
| `is_simulation` | `false` | 停用對硬體的 PWM 輸出 |
| `use_sim_time` | `false` | 使用模擬時鐘 |
| `rviz` | `true` | 啟動 RViz |
| `rviz_config` | AutoSDV 的 `rviz/autosdv.rviz` | 要載入的 RViz 版面配置 |

## 啟動範例

| 用途 | 接在 `vehicle_id:=my_car` 之後的參數 |
|---------|--------------------------------------|
| 戶外，使用 GNSS 與 RTK | `use_gnss:=true` |
| 室內，使用以 GLIM 製作的地圖 | `map_path:=<map_dir> localization_preset:=indoor pose_source:=ndt use_ntrip:=false` |
| 沒有地圖也沒有定位 | `use_mapless_mode:=true` |
| 從頭到尾使用 CUDA 點雲管線 | `pointcloud_backend:=cuda localization_pointcloud_backend:=cuda` |
| 相機與 LiDAR 融合，含交通號誌 | `perception_preset:=camera_lidar_fusion` |
| 僅定位 | `launch_perception:=false launch_planning:=false launch_control:=false` |

## 系統停止

在啟動的終端機中按 Ctrl-C；之後 `ros2 node list` 應該什麼都不印出。如果仍有節點殘留，參閱[退回階梯](../tutorial/06-play-launch.md#退回階梯)。紀錄在 `play_log/latest/` 中。
車輛無法進入自動駕駛或不移動時，參閱[啟動與行駛除錯](../guides/customizing/debugging.md)。
