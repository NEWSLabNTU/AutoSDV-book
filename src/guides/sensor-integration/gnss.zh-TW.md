<!--
Translation Metadata:
- Source file: gnss.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# GNSS 感測器

GNSS 接收器的設定。每台車的 GNSS 預設都是關閉的；以 `use_gnss:=true` 開啟。沒有它時，由你在 RViz 中給定初始姿態。

| `gnss_receiver` | 接收器 | RTK | 定位解主題 |
|---|---|---|---|
| `ublox` | u-blox ZED-F9R (SimpleRTK2B Fusion) | 有，約 2 cm | `/sensing/gnss/ublox/nav_sat_fix` |
| `septentrio` | Septentrio mosaic-X5 | 有，約 2 cm | `/sensing/gnss/septentrio/nav_sat_fix` |
| `garmin` | Garmin GPS 18x | 沒有，約 3-5 m | `/sensing/gnss/garmin/fix` |

`autoware_gnss_poser` 會把定位解轉成地圖座標系中的姿態，發佈在 `/sensing/gnss/pose` 與 `/sensing/gnss/pose_with_covariance`。

啟動檔是 [`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch/launch) 中的 `gnss.launch.xml` 與 `ntrip.launch.xml`。

## u-blox ZED-F9R

| | |
|---|---|
| 連接 | USB，裝置名稱為 `/dev/ublox-gps` |
| 裝置規則 | `./setup.sh --run --only ublox-udev`；之後請登出再登入 |
| 驅動程式 | `ublox_gps` |
| 設定 | 同一套件中的 `config/zed_f9r_rover.yaml`：10 Hz、rover 模式、座標系 `gnss_base_link` |
| 天線 | 位於最高點，對天空的視野無遮蔽 |

### RTK 修正

NTRIP 用戶端透過網際網路接收 RTCM 修正資料，並交給接收器。使用 `gnss_receiver:=ublox` 且 GNSS 開啟時它就會啟動，除非設定 `use_ntrip:=false`。

| `ntrip.launch.xml` 參數 | 預設值 |
|---|---|
| `host`、`port` | `210.241.63.193`、`81`（e-GNSS 台灣 VRS） |
| `mountpoint` | `Taiwan` |
| `username`、`password` | `FIXME`：在這裡設定你自己的帳號，並且不要 commit 它 |

| 主題 | 內容 |
|---|---|
| `/sensing/gnss/ublox/nmea_sentence` | 接收器的位置，送往該服務 |
| `/sensing/gnss/ntrip/rtcm` | 修正資料，約 1 Hz |
| `/sensing/gnss/ublox/rxmrtcm` | 接收器是否接受它們 |

### 定位狀態

`nav_sat_fix` 中的 `status.status`，由 u-blox 驅動程式設定：

| 值 | 意義 |
|---|---|
| `-1` | 沒有定位解 |
| `0` | 有定位解，但沒有 RTK 固定解 |
| `2` | RTK 固定解 |

## Garmin GPS 18x

| | |
|---|---|
| 連接 | USB 序列埠（FTDI），以 9600 baud 從 `/dev/ttyUSB0` 讀取 |
| 驅動程式 | `nmea_reader` 與 `nmea_navsat_driver` |
| 座標系 | `gps` |
| 設定 | `gnss.launch.xml` 中的節點參數 |

這裡不使用 `gpsd`。如果它正在機器上執行，請停止它：只有一支程式能讀取該連接埠。

## Septentrio

驅動程式是 `septentrio_gnss_driver`，以它自己的 `mosaic_x5_rover.launch.xml` 與設定啟動。
