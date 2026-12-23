<!--
Translation Metadata:
- Source file: camera.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 相機感測器

ZED X Mini（`camera_model:=zedxm`）與 USB 相機（`camera_model:=usb`）的設定。`camera_model:=none` 不啟動任何相機；搭配 `imu_source:=zed` 時，ZED 仍會執行，但只為了它的 IMU。

除非路徑另有說明，這裡提到的檔案都在 [`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch) 中。

## ZED X Mini

| | |
|---|---|
| 連接 | 以 GMSL 連到 Jetson 中的 ZED Link Duo 擷取卡 |
| 軟體 | ZED SDK 5.4.1；參閱 [ZED SDK 安裝](../../getting-started/installation/zed-sdk.md) |
| 驅動程式 | `zed_components`，位於子模組 [`src/sensor_component/external/zed-ros2-wrapper/`](https://github.com/NEWSLabNTU/zed-ros2-wrapper/tree/bb8c6758a0689ae7a54ee4dfb1162851ecb05472) 中 |
| 啟動檔 | `launch/zed_with_object_detection.launch.xml` |
| 安裝座標系 | `zedxm_camera_link`，取自該車的 `sensor_kit_calibration.yaml` |

### ZED 主題

| 主題 | 內容 |
|---|---|
| `/sensing/camera/zedxm/rgb/color/rect/image` | 校正後的彩色影像；壓縮版本在後面加上 `/compressed` |
| `/sensing/camera/zedxm/rgb/color/rect/camera_info` | 它的相機資訊 |
| `/sensing/camera/zedxm/point_cloud/cloud_registered` | 彩色點雲 |
| `/sensing/camera/zedxm/imu/data` | IMU；參閱 [IMU 感測器](./imu.md) |
| `/sensing/camera/zedxm/obj_det/objects` | 偵測到的物件，ZED 訊息型別 |
| `/perception/object_recognition/detection/camera_objects` | 相同的物件，以 Autoware 訊息表示 |

影像與點雲只在有人訂閱時才發佈。

### ZED 參數

驅動程式依序載入這些檔案，後面的檔案會覆寫前面的：

| 檔案 | 載入時機 | 內容 |
|---|---|---|
| `zed_wrapper/config/common_stereo.yaml` | 一律載入 | 所有 ZED 型號共通的設定 |
| `zed_wrapper/config/zedxm.yaml` | 一律載入 | 解析度、幀率、曝光 |
| `config/zed_object_detection.yaml` | 開啟物件偵測時 | AutoSDV 的偵測設定 |
| `config/zed_imu_qos.yaml` | 一律載入 | 讓 IMU 主題成為 Reliable，這是 `imu_corrector` 所要求的 |

| 參數 | 值 | 選項 |
|---|---|---|
| `general.grab_resolution` | `HD1200` | `HD1200`、`HD1080`、`SVGA`、`AUTO` |
| `general.grab_frame_rate` | 30 | HD1200 與 HD1080：15、30、60。SVGA：最高 120 |
| `general.pub_frame_rate` | 0（擷取頻率）；開啟物件偵測時為 15 | 最高為擷取頻率 |
| `depth.depth_mode` | `NEURAL_LIGHT` | `NONE`、`NEURAL_LIGHT`、`NEURAL`、`NEURAL_PLUS` |
| `depth.point_cloud_freq` | 10；開啟物件偵測時為 15 | 最高為擷取頻率 |

`depth_mode: NONE` 也會關閉位置追蹤與物件偵測。

### 物件偵測

`enable_zed_object_detection:=true` 或 `false` 會覆寫感測器組合：`robin_zed` 與 `vlp32c_zed` 會開啟它，`vlp16_zed` 則保持關閉。`config/zed_object_detection.yaml` 中的設定：

| 參數 | 值 |
|---|---|
| `object_detection.detection_model` | `MULTI_CLASS_BOX_ACCURATE`（另有 `_MEDIUM`、`_FAST`） |
| `object_detection.max_range` | 20 m |
| `object_detection.class.<class>.enabled` | people、vehicle、animal |
| `object_detection.class.<class>.confidence_threshold` | 這三類皆為 40 |

SDK 4 的參數名稱（`model`、`mc_people`、單一的 `confidence_threshold`）已不存在。

### 命名空間的變通做法

wrapper 自己的 `zed_camera.launch.py` 會忽略引入它的 XML 啟動檔的命名空間。因此，感測器套件自行把組件 `stereolabs::ZedCamera` 載入到容器 `/sensing/camera/zedxm/zed_container` 中。在你自己的啟動檔中也請這樣做。

這個容器啟動時不帶 `DISPLAY` 與 `LD_PRELOAD`，因為在使用 VNC 顯示器或載入 VirtualGL 時，ZED 的擷取函式庫會無法開啟相機。

### ZED 工具

```bash
just tool zed        # 僅 ZED 節點，主題前綴為 /zedxm/zed_node
ZED_Explorer         # 即時畫面，來自 SDK
ZED_Calibration      # 校正工具，來自 SDK
```

## USB 相機

`camera_model:=usb` 會啟動四個 `gscam` 節點，每台相機一個：

| 相機 | 裝置 | 影像主題 | 設定 |
|---|---|---|---|
| 前 | `/dev/video0` | `/sensing/camera/front/image_raw` | `config/usb_camera_front.yaml` |
| 後 | `/dev/video1` | `/sensing/camera/rear/image_raw` | `config/usb_camera_rear.yaml` |
| 左 | `/dev/video2` | `/sensing/camera/left/image_raw` | `config/usb_camera_left.yaml` |
| 右 | `/dev/video3` | `/sensing/camera/right/image_raw` | `config/usb_camera_right.yaml` |

`camera_info` 與每個影像主題並列。前方相機的設定是 1920x1080、30 Hz，由 Jetson 的硬體解碼器解碼。裝置是每個檔案中 `gscam_config` 管線的一部分：請在那裡更改。`v4l2-ctl --list-devices` 會列出相機。

它們的姿態是 `sensor_kit_calibration.yaml` 中的 `usb_camera_*` 項目，都是標稱值。
