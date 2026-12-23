<!--
Translation Metadata:
- Source file: troubleshooting.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 感測器疑難排解

依感測器分類的症狀、原因與修正。主題、頻率、座標系與轉換的檢查在[感測器啟動](../../tutorial/08-bring-up-sensors.md)中，檢視指令則在[執行時檢視](../../concepts/inspecting.md)中。

節點的紀錄在 `play_log/latest/node/<node_name>/`（`out` 與 `err`）中，也可在連接埠 8081 的網頁介面中查看。

## 任何感測器

| 症狀 | 原因 | 修正 |
|---|---|---|
| 沒有該感測器的主題 | 感測器組合不包含它，或驅動程式失敗 | 檢查該車預設組態中的 `sensor_suite`，再看驅動程式的紀錄 |
| 資料出現在錯誤的位置或是旋轉的 | 校正中的項目錯誤 | 編輯該車的 `sensor_kit_calibration.yaml`（公尺與弧度）並重新啟動；不需重新建置 |
| 編輯校正檔沒有任何作用 | 那是另一台車的檔案 | 編輯你所啟動的 `vehicle_id` 的資料夾 |
| 訊息遺失、點雲有缺口 | 核心的 socket 緩衝區太小 | `./setup.sh --rerun cyclonedds-sysctl` |
| CPU 負載高 | 物件偵測或感知 | `enable_zed_object_detection:=false`、`launch_perception:=false` 或 `launch_system_monitor:=false` |
| 序列裝置或相機出現 permission denied | 你的使用者不在群組中 | `sudo usermod -aG dialout,video $USER`，然後登出再登入 |

在 Jetson 上，請用 `tegrastats` 或 [`scripts/profiling/jetson_gpu_sampler.py`]([[ autosdv_src ]]/scripts/profiling/jetson_gpu_sampler.py) 查看 GPU 負載；`nvidia-smi` 不會回報它。

## LiDAR

| 症狀 | 原因 | 修正 |
|---|---|---|
| 沒有原始點雲 | 沒有網路連線 | `ping` LiDAR 並設定電腦的位址；兩者都在 [LiDAR 感測器](./lidar.md)中 |
| `ping` 可通，沒有原始點雲 | 防火牆，或 Velodyne 把資料送到另一個位址 | `sudo ufw allow from <lidar_ip>`；在感測器上設定目的位址 |
| 有原始點雲，但 `concatenated/pointcloud` 沒有動靜 | 沒有到 `base_link` 的轉換 | 保持 `launch_vehicle` 開啟；檢查 `tf2_echo base_link <frame>` |
| Robin-W 的點雲直立或上下顛倒 | 缺少它的旋轉 | `roll: 3.14159`、`pitch: -1.5708`；參閱[座標轉換](./lidar.md#座標轉換) |
| Robin-W 的時間戳相差數年或 37 s | 時鐘未同步 | 開機後等待 2.5 分鐘，然後檢查[時鐘同步](./lidar.md#時鐘同步)中的兩個服務 |
| 啟動中止，`ValueError` 提到每點時間偏移量 | `pointcloud_backend:=cuda` 搭配了 `cube1` | 使用 `pointcloud_backend:=cpu` |
| CUDA 前處理器拒絕 Robin-W 的點雲 | 驅動程式以 `PointXYZIRC` 建置 | 以預設的 `POINT_TYPE` 重新建置 `seyond` |

第一次啟動感知時，會花 10-30 分鐘編譯 TensorRT 模型。如果模型目錄不可寫入，每次啟動都會重複這個過程；參閱 [TensorRT 引擎](../../reference/commands.md#tensorrt-引擎)。

## 相機

| 症狀 | 原因 | 修正 |
|---|---|---|
| `ZED_Explorer` 找不到相機 | GMSL 線、擷取卡或其驅動程式 | 檢查線路，把相機的電源關閉再開啟，重新啟動 Jetson |
| 停在 `=== CAMERA OPENING ===` | 空的或失效的 `DISPLAY`，或 `LD_PRELOAD` 中的 VirtualGL | 感測器套件會清除這兩者；在你自己的 shell 中，請先 `unset DISPLAY LD_PRELOAD` |
| `CAMERA STREAM FAILED TO START` 或 `(Argus) Error Timeout` | ZED X 的常駐程式卡住了 | `sudo service zed_x_daemon restart`，等待 25 s，再重新啟動。只重新啟動 `nvargus-daemon` 是不夠的 |
| 缺少 `zed_components`，或它無法建置或載入 | 沒有 ZED SDK，或版本不是 5.4.1 | `./setup.sh --run --only zed-sdk --yes` 會印出已安裝的版本 |
| 影像主題沒有動靜 | 沒有人訂閱它 | 正常；對它執行 `ros2 topic hz` 就會讓它開始 |
| 主題位於 `/zedxm/zed_node` 之下 | 使用了 wrapper 自己的啟動檔 | 參閱[命名空間的變通做法](./camera.md#命名空間的變通做法) |
| 透過 VNC 的 RViz 是黑的或當掉 | VNC 桌面沒有 GPU | TurboVNC 搭配 VirtualGL：`./setup.sh --run --only turbovnc-virtualgl turbovnc-xstartup` |

常駐程式的紀錄是 `journalctl -u zed_x_daemon`。

## IMU

| 症狀 | 原因 | 修正 |
|---|---|---|
| 沒有 `/sensing/camera/zedxm/imu/data` | ZED 沒有在執行 | 參閱[相機](#相機) |
| 原始主題有資料，`/sensing/imu/imu_data` 沒有動靜 | 沒有到 `zedxm_imu_link` 的轉換 | 檢查 `tf2_echo base_link zedxm_imu_link` |
| 同上，並出現 QoS 不相容的警告 | 原始主題是 Best Effort | 對它執行 `ros2 topic info -v` 必須顯示 `RELIABLE`；這由 `zed_imu_qos.yaml` 設定 |
| 車輛靜止時朝向漂移 | 陀螺儀偏差錯誤 | 量測偏差，並編輯該車的 `imu_corrector.param.yaml` |

## GNSS

| 症狀 | 原因 | 修正 |
|---|---|---|
| 沒有 `/sensing/gnss` 主題 | 該車的預設組態關閉了 GNSS | `use_gnss:=true` |
| 缺少 `/dev/ublox-gps` | 沒有安裝 udev 規則 | `./setup.sh --run --only ublox-udev`，然後重新插上 |
| 狀態一直是 `-1` | 衛星太少 | 移到開闊天空下，檢查天線線路，冷啟動後最多等待 10 分鐘 |
| 沒有 `/sensing/gnss/ntrip/rtcm` | 沒有網際網路，或沒有帳號 | 在 `ntrip.launch.xml` 中設定 `username` 與 `password` |
| 有收到修正資料，狀態一直是 `0` | 解尚未收斂 | 最多等待 10 分鐘；把天線放得更高，並遠離會反射的表面 |
| 沒有 Garmin 資料 | 裝置名稱不同，或 `gpsd` 佔用了連接埠 | 檢查 `ls /dev/ttyUSB*`；停止 `gpsd` |

## 問題回報

請先搜尋 [AutoSDV issues](https://github.com/NEWSLabNTU/AutoSDV/issues)。建立新的 issue 時，請提供車輛與其感測器、完整的啟動指令、`ros2 topic list` 的輸出，以及相關節點在 `play_log/latest/` 中的紀錄。
