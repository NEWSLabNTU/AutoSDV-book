<!--
Translation Metadata:
- Source file: 08-bring-up-sensors.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 8. 感測器啟動

第一個在實體車上進行的章節。你只啟動車輛的感測器，並逐一檢查：主題存在、以正確的頻率發佈、標示了正確的座標系，而且該座標系位於感測器真正的位置。動力系統全程保持關閉。

| | |
|---|---|
| **你需要** | 一台電腦電池已充電的 AutoSDV 車輛（一顆 VLP-16 或 Robin-W LiDAR，以及一台 ZED X Mini）、一個能讓車輪離地的支架或箱子、一台能連上車輛 Wi-Fi 的筆電 |
| **時間** | 大約一小時 |
| **先備內容** | [play_launch](06-play-launch.md)、[ROS 2 節點、主題與啟動檔](07-ros2-instrumenting-a-drive.md)、[執行時檢視](../concepts/inspecting.md) |

![頂部支架上裝有 Velodyne VLP-16 的 AutoSDV 車輛](../figures/vehicles/car-a/front-three-quarter.webp)

*一台在頂部支架上裝有 Velodyne VLP-16 的 AutoSDV 車輛。*

## 感測器套件

驅動程式把每個裝置的封包轉換成 ROS 2 訊息，訊息標示它是在哪個座標系中量測的，而感測器套件的 TF 樹說明該座標系位於車上的哪裡。三者全都正確，主題才有用處。

![感測器套件：LiDAR、ZED X Mini 與霍爾感測器，各自經過驅動程式與處理步驟，到達堆疊所讀取的主題；sensor_kit_calibration.yaml 則成為 /tf_static](../figures/diagrams/sensor-kit.webp)

*LiDAR 的原始主題，Robin-W 是 `/sensing/lidar/iv_points`，VLP-16 是 `/sensing/lidar/velodyne_points`。完整的主題名稱見步驟 4。*

## 步驟 1：動力系統關閉下的開機

上層電池供電給電腦與感測器，下層的供電給馬達與轉向（參閱[車輛組裝](../getting-started/hardware-assembly.md)）。

1. 把車放在支架或箱子上，讓四個車輪全部離地。
2. 在開關 **關閉** 的狀態下裝入上層電池，接好線，再打開開關。
3. 整章期間，下層（動力）電池的開關都保持 **關閉**；如此不論軟體做什麼，馬達都不可能轉動。
4. 等待電腦開機。

用你的筆電連上車輛的 Wi-Fi 熱點並登入，位址通常是 `10.42.0.1`：

```bash
ssh <user>@10.42.0.1
cd ~/AutoSDV
```

在車上的桌面執行 RViz，用 RDP（遠端桌面連線、Remmina）連到同一個位址，或使用 VNC（見[疑難排解](#疑難排解)）：車上的中介軟體綁定在它的 loopback 介面，所以你筆電上的 RViz 看不到任何主題。

## 步驟 2：各車的感測器設定

在車上執行的每個啟動都要帶 `vehicle_id`，它指名這台車的 **實例**：`src/param/autoware_individual_params/individual_params/config/<vehicle_id>/` 中存放該車專屬數值的資料夾（屬於 `individual_params` 套件）。這個參數是必填的，沒有預設值，因為各車的停止 PWM 不同，用錯數值會讓車子開動而不是停下。

把 `sim`（模擬的標稱車）複製成新名稱，建立你自己的實例，然後重新建置這個套件，讓啟動檔與工具找得到它：

```bash
cd ~/AutoSDV/src/param/autoware_individual_params/individual_params/config
cp -r sim my_car
cd ~/AutoSDV
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-select individual_params
```

用 `just build` 也可以。接受 `--vehicle-id` 的工具會列出已安裝的資料夾，所以建置之後 `my_car` 就會出現在它們的選項中。資料夾裡的檔案：

- `autosdv.preset.yaml`：感測器組合（見下表）與 `use_gnss`
- `autosdv_vehicle/actuator.param.yaml`：停止 PWM，以及[第 9 章](09-drive-the-vehicle.md)量測的其他數值；`sim` 的數值只是標稱的佔位值
- `autosdv_sensor_kit/sensors_calibration.yaml`：`base_link` 到 `sensor_kit_base_link`
- `autosdv_sensor_kit/sensor_kit_calibration.yaml`：`sensor_kit_base_link` 到每個感測器座標系（`vlp16`、`robin_w`、`zedxm_camera_link`……）

編輯時順便替換從 `sim` 複製來的開頭註解：每個檔案的開頭應該說明哪些項目是在你的車上量測的，哪些仍是套件預設值。感測器組合再選擇各個感測器：

| `sensor_suite` | LiDAR | 相機 | IMU | GNSS |
|---|---|---|---|---|
| `vlp16_zed` | `vlp16` | `zedxm` | ZED 內建 | 關閉 |
| `robin_zed` | `robin-w` | `zedxm` | ZED 內建 | 關閉 |

`sim` 一開始是 `robin_zed`；VLP-16 車請設為 `vlp16_zed`。[在車上執行](../running/on-the-vehicle.md)有實例的完整說明。

## 步驟 3：僅啟動感測器

啟動感測與車輛描述（它會發佈 `/tf_static`），其他全部關閉：

```bash
just launch "vehicle_id:=my_car launch_system:=false launch_map:=false \
  launch_localization:=false launch_perception:=false launch_planning:=false \
  launch_control:=false launch_system_monitor:=false"
```

`my_car` 是步驟 2 建立的實例。所有參數都要放進 **單一個加引號的字串** 裡。這會啟動：

- **感測**：LiDAR 驅動程式、ZED、`imu_corrector`，以及把 LiDAR 點雲轉到 `base_link` 的直通節點。
- **車輛**（`launch_vehicle`，保持開啟）：發佈 `/tf_static` 的機器人描述，以及車輛介面，其中的 `velocity_report` 節點負責讀取輪速感測器。

規劃與控制都關閉時，沒有東西會送出行駛命令。從車上桌面的終端機執行時，`just launch` 會開啟 RViz；透過 SSH 時它會傳入 `rviz:=false`，而你在步驟 6 再開啟 RViz。位於 `http://10.42.0.1:8081` 的 play_launch 網頁介面會列出每個節點與它的紀錄。

當車上的硬體與預設組態不同時，可以覆寫單一感測器，例如 `camera_model:=none` 或 `lidar_model:=vlp16`。參閱[選擇感測器](../running/on-the-vehicle.md#選擇感測器)。

??? note "`robin_zed` 會開啟 ZED 的物件偵測"

    `robin_zed` 組合會開啟 ZED 的物件偵測，它會載入一個模型，並以 15 Hz 發佈影像。使用 `vlp16_zed` 時，影像頻率跟隨相機的 30 Hz。若要較輕的負載，請加上 `enable_zed_object_detection:=false`。

## 步驟 4：主題、頻率與座標系檢查

在車上的第二個終端機（再次 `ssh`、`cd ~/AutoSDV`）：

```bash
ros2 topic list -t | grep -E '^/(sensing|vehicle/status)'
```

本章要檢查的主題：

| 感測器 | 主題 | 型別 | `header.frame_id` | 頻率 |
|---|---|---|---|---|
| Robin-W，原始 | `/sensing/lidar/iv_points` | `sensor_msgs/msg/PointCloud2` | `robin_w` | 10 Hz（一幀 100 ms） |
| VLP-16，原始 | `/sensing/lidar/velodyne_points` | `sensor_msgs/msg/PointCloud2` | `vlp16` | 10 Hz（`rotation_speed: 600` rpm） |
| LiDAR，位於 `base_link` | `/sensing/lidar/concatenated/pointcloud` | `sensor_msgs/msg/PointCloud2` | `base_link` | 與原始頻率相同 |
| ZED 影像 | `/sensing/camera/zedxm/rgb/color/rect/image` | `sensor_msgs/msg/Image` | 實測 | 15 或 30 Hz（步驟 3） |
| ZED 相機資訊 | `/sensing/camera/zedxm/rgb/color/rect/camera_info` | `sensor_msgs/msg/CameraInfo` | 與影像相同 | 與影像相同 |
| ZED IMU，原始 | `/sensing/camera/zedxm/imu/data` | `sensor_msgs/msg/Imu` | 實測 | 約 100 Hz |
| IMU，已修正 | `/sensing/imu/imu_data` | `sensor_msgs/msg/Imu` | 實測 | 與原始 IMU 相同 |
| 輪速 | `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | `base_link` | 20 Hz |

對你那台車上的每一項，檢查三件事：

```bash
ros2 topic hz /sensing/lidar/iv_points                        # 頻率及其離散程度
ros2 topic echo /sensing/lidar/iv_points --once --field header.frame_id
ros2 topic delay /sensing/lidar/iv_points                     # 時間戳的延遲
```

- **頻率。** 讓 `ros2 topic hz` 執行十秒。平均值正確但標準差很大，和平均值偏低是不同的問題；參閱[執行時檢視](../concepts/inspecting.md)。
- **座標系。** 記下每個標示為 *實測* 的列的座標系，供步驟 5 使用。
- **時間戳的延遲。** 預期是一個小而穩定的延遲（對 LiDAR 約是一幀加上傳輸時間）。數年或負值的延遲，表示感測器用它自己的時鐘標記資料。

ZED 只在有人訂閱時才發佈影像，所以一個列得出來、但在你對它執行 `ros2 topic hz` 之前沒有動靜的主題是正常的。

## 步驟 5：感測器套件的 TF

機器人描述會依你那台車的 `sensor_kit_calibration.yaml` 為每個感測器發佈一個靜態轉換。檢查步驟 4 中的每個座標系：

```bash
ros2 run tf2_ros tf2_echo base_link robin_w             # Robin-W 車
ros2 run tf2_ros tf2_echo base_link vlp16               # VLP-16 車
ros2 run tf2_ros tf2_echo base_link zedxm_camera_link
ros2 run tf2_ros tf2_echo base_link zedxm_imu_link
```

每一道都應該在一秒內印出平移與旋轉。把它們和 `sensors_calibration.yaml`（`base_link` 到 `sensor_kit_base_link`）加上 `sensor_kit_calibration.yaml` 中該感測器的項目比較。若要看整棵樹：

```bash
cd ~/AutoSDV/tmp && ros2 run tf2_tools view_frames      # 寫出 frames_<date>.pdf
```

- **Robin-W 是以它自己的軸向安裝的**（x 向上、y 向右、z 向前）；它項目中的 `roll: 3.14159` 與 `pitch: -1.5708` 把它們轉成 ROS 的軸向。點雲旋轉了 90 度時，先檢查這裡。
- **ZED 的 IMU 座標系來自 ZED 驅動程式**，發佈在 `/tf` 上，而不是 YAML。沒有它，`imu_corrector` 會丟棄每一則 IMU 訊息。
- **有些姿態只是佔位值。** 在套件預設值中（`sim` 以及你複製出來的實例都由此開始），每顆 LiDAR 都位於 `sensor_kit_base_link` 的原點，只有旋轉是正確的。請把開頭註解稱為未量測的項目視為近似值；第 10 章會量測相機。

## 步驟 6：RViz 視覺化

在車上的桌面，於 `~/AutoSDV` 中執行：

```bash
just tool rviz
```

僅啟動感測器時，沒有東西發佈版面配置的固定座標系 `map`，所以請在 *Global Options* 中把 **Fixed Frame** 設為 `base_link`。接著：

1. `/sensing/lidar/concatenated/pointcloud` 的 **PointCloud2** 顯示項應該會填入資料。如果它一直是空的，請把它的 **Reliability Policy** 設為 *Best Effort*。
2. 加入 **TF** 顯示項。每個感測器座標系都應該出現在車上。
3. 加入 `/sensing/camera/zedxm/rgb/color/rect/image` 的 **Image** 顯示項。

然後用眼睛檢查：

- 點雲中的地板是 **平坦且水平的**。
- 走到車子前方：你會沿著 **+x**（紅色）出現，同時也出現在影像中。
- 走到車子的左側：你會朝 **+y**（綠色）移動。

在 `base_link` 而不是 LiDAR 自己的座標系中檢視，才能驗證轉換。

## 步驟 7：輪速感測器

霍爾感測器由電腦供電，所以在動力系統關閉時也能運作：

```bash
ros2 topic echo /vehicle/status/velocity_status --field longitudinal_velocity
```

它的讀數是 `0.0`。把車從支架上放下來（在支架上懸吊會讓車輪下垂而遠離感測器），慢慢推動：車子滾動時數值會上升，停止後約一秒內回到 `0.0`。感測器計算的是磁鐵數而不是方向，所以往後推時讀數同樣是正的。車輪尺寸與磁鐵數量在車輛介面的 `params/velocity_report.yaml` 中（`wheel_diameter`、`markers_per_rotation`）。

## 步驟 8：感測器錄製

在你繞著車子走動時錄製十到二十秒，恰好指名你檢查過的主題（VLP-16 車請把 `/sensing/lidar/iv_points` 換成 `/sensing/lidar/velodyne_points`）：

```bash
mkdir -p ~/AutoSDV/rosbags
ros2 bag record -o ~/AutoSDV/rosbags/sensors_check \
  /tf /tf_static \
  /sensing/lidar/iv_points /sensing/lidar/concatenated/pointcloud \
  /sensing/camera/zedxm/rgb/color/rect/image/compressed \
  /sensing/camera/zedxm/rgb/color/rect/camera_info \
  /sensing/camera/zedxm/imu/data /sensing/imu/imu_data \
  /vehicle/status/velocity_status
```

以 Ctrl-C 停止，然後檢查每個主題都有訊息，且數量與步驟 4 的頻率相符：

```bash
ros2 bag info ~/AutoSDV/rosbags/sensors_check
```

`/tf` 帶有 ZED 的 IMU 那一段轉換。壓縮影像讓 bag 保持較小。

!!! warning "`just bag record` 錄製的是固定清單"

    `just bag record` 從 [`scripts/rosbag/outdoor_topics.txt`]([[ autosdv_src ]]/scripts/rosbag/outdoor_topics.txt) 讀取它的主題。如果你那台車的 LiDAR 主題或 `/tf_static` 不在其中，bag 就不會包含它們。

## 步驟 9：關機

在 `just launch` 的終端機按 Ctrl-C；play_launch 會停止整個行程群組。確認沒有東西殘留：

```bash
ros2 node list          # 應該什麼都不印出
```

取下上層電池之前，先關閉它的開關。

## 疑難排解

| 症狀 | 原因 | 修正 |
|---|---|---|
| 啟動失敗，錯誤訊息提到 `vehicle_id` | 這個參數是必填的 | 在加引號的字串中加入 `vehicle_id:=my_car`（你的實例，見步驟 2） |
| 啟動時採用預設值，忽略了你的參數 | 寫成了 `just launch ARGS="..."` | 寫成 `just launch "..."`；這個 recipe 會拒絕 `ARGS=` 的寫法 |
| 第二個終端機看不到任何主題 | 中介軟體或 `ROS_DOMAIN_ID` 與啟動的終端機不同 | 以和第一個相同的方式開啟（`cd ~/AutoSDV`），再執行一次 `ros2 topic list` |
| 沒有 `/sensing/lidar/iv_points`（Robin-W） | 連不到 LiDAR | `ping 172.168.1.10`；檢查乙太網路線與電腦在該連線上的位址；在網頁介面中閱讀驅動程式的紀錄 |
| 沒有 `/sensing/lidar/velodyne_points`（VLP-16） | 連不到 LiDAR，或它沒有把資料送到這台電腦 | `ping 192.168.10.11`（`VLP16.param.yaml` 中的 `sensor_ip`）；檢查介面盒的電源與線路 |
| LiDAR 原始主題正常，`concatenated/pointcloud` 沒有動靜 | 直通節點無法轉換到 `base_link` | `tf2_echo base_link robin_w`（或 `vlp16`）；如果失敗，表示 `launch_vehicle` 已關閉，或車輛描述載入失敗 |
| Robin-W 的 `ros2 topic delay` 顯示數年，或時鐘顯示為 2022 年 12 月 | LiDAR 的時鐘尚未與電腦同步 | 開機後等待約 2.5 分鐘；如果持續發生，請參閱 AutoSDV 儲存庫中的 [`docs/guides/robin_w_ptp.md`]([[ autosdv_src ]]/docs/guides/robin_w_ptp.md) |
| RViz 中的點雲是空的，但 `ros2 topic hz` 顯示 10 Hz | RViz 以 Reliable 訂閱，發佈者是 Best Effort | 把顯示項的 Reliability Policy 設為 Best Effort |
| RViz 中的點雲是一面垂直的牆或是傾斜的 | LiDAR 座標系的旋轉錯誤 | 檢查你那台車的 `sensor_kit_calibration.yaml` 中該感測器的 `roll`、`pitch`、`yaw` |
| ZED 停在 `=== CAMERA OPENING ===` | 空的或失效的 `DISPLAY`，或 `LD_PRELOAD` 中的 VirtualGL，傳到了相機行程 | 感測器套件會為它的 ZED 容器清除這兩者；以其他方式執行 ZED 時，請先 `unset DISPLAY` |
| ZED 紀錄：`CAMERA STREAM FAILED TO START` 或 `(Argus) Error Timeout` | ZED X 的常駐程式卡住了 | `sudo service zed_x_daemon restart`，等待 25 秒，再重新啟動 |
| `/sensing/camera/zedxm/imu/data` 為 100 Hz，`/sensing/imu/imu_data` 沒有動靜 | 沒有到 `zedxm_imu_link` 的 TF，或 QoS 不相符 | `tf2_echo base_link zedxm_imu_link`；`ros2 topic info -v /sensing/camera/zedxm/imu/data` 應該顯示 `RELIABLE`；參閱 [`docs/guides/zed_camera.md`]([[ autosdv_src ]]/docs/guides/zed_camera.md) |
| 透過 VNC 的 RViz 顯示黑色視窗或當掉 | VNC 桌面背後沒有 GPU | 使用 TurboVNC 搭配 VirtualGL（`./setup.sh --run --only turbovnc-virtualgl turbovnc-xstartup`，每台車一次），啟動 `vncserver :2`，執行 `vglrun -d :1 rviz2` |
| 轉動車輪時 `velocity_status` 停在 0 | 霍爾感測器偵測不到磁鐵，或接在另一個腳位 | 慢慢轉動車輪，KY-003 上的 LED 應該每經過一顆磁鐵就閃一次；腳位是 `velocity_report.yaml` 中的 `pin`（BOARD 編號） |
| bag 中沒有 LiDAR | `just bag record` 使用的清單不含你的 LiDAR | 使用步驟 8 中明確列出主題的指令錄製 |

## 成果

車輛的感測器能在不駕駛的情況下運作，每一個都已從頭到尾檢查過，而它們的一份短 bag 可以在桌前用 `ros2 bag play` 重播。[第 9 章](09-drive-the-vehicle.md)會打開動力系統，並第一次駕駛這台車。
