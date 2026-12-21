<!--
Translation Metadata:
- Source file: core-components.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 核心組件

車輛的零件清單。零件如何組合參閱[車輛組裝變體](../../platform-models.md)，如何安裝參閱[車輛組裝](../../getting-started/hardware-assembly.md)，如何連接則參閱[配線圖](./wiring-diagrams.md)。

## 基礎車輛

每一種組裝都使用這些零件。

| 類別 | 零件 | 型號 |
|---|---|---|
| 底盤 | RC 卡車套件，16 × 11 × 5 英吋 | Tekno TKR9500 |
| 動力系統 | 無刷馬達 | 4274，1500 kV |
| | 電子調速器（ESC） | Dynamite Fuze 無刷 |
| | 轉向伺服 | 型號待記錄 |
| | PWM 驅動器 | PCA9685，16 通道 |
| | RC 遙控器與接收器 | 型號待記錄 |
| | 切換開關，選擇 Orin 或遙控器 | 型號待記錄 |
| 電腦 | 車載電腦 | NVIDIA Jetson AGX Orin Developer Kit，64 GB 或 32 GB |
| | 儲存裝置 | Micron P3 Plus 1000 GB SSD |
| 相機 | 內建 IMU 的立體相機 | ZED X Mini，2.2 mm 鏡頭，附偏光鏡 |
| | 擷取卡 | ZED Link |
| | 相機線 | GMSL2 Fakra，母對母，0.3 m |
| 速度感測器 | 霍爾效應模組 | KY-003 |
| | 車輪磁鐵 | 12 顆小型釹磁鐵 |
| 電源 | 上層電池，供電給電腦與感測器 | Gens ACE 5000 mAh 45C 22.2 V 6S1P，XT60 |
| | 下層電池，供電給動力 | 11.1 V 3S LiPo，型號待記錄 |
| | DC-DC 轉換器 | 24 V 輸入，12 V 10 A 輸出 |
| | 斷路器 | 4230-T110-K0BE-8AB8 |
| | 電池電壓監視器，每顆電池一個 | 型號待記錄 |

*表 1. 車輛的核心零件。*

車輛的 IMU 就是 ZED X Mini 內的那一個。沒有獨立的 IMU。

### Jetson 介面

| 介面 | 連接埠 |
|---|---|
| Ethernet | 一個 RJ45，最高 10 GbE；由 LiDAR 使用 |
| USB | 4 × USB 3.2 Type-A、2 × USB 3.2 Type-C |
| GPIO | [40 針腳排針](./wiring-diagrams.md#jetson-agx-orin-40-針腳排針)，具備 I2C、SPI、UART 與 PWM |
| PCIe | M.2 Key M 與 Key E 插槽 |
| 顯示 | DisplayPort |

## LiDAR 感測器

LiDAR 是選配，車輛一次搭載一個。

| 型號 | 類型 |
|---|---|
| Seyond Robin-W | 固態，水平視野 120° |
| Velodyne VLP-32C | 旋轉式，360°（已停產） |
| Velodyne VLP-16 | 旋轉式，360° |
| Blickfeld Cube1 | 固態，水平視野 70°（已停產） |

*表 2. 支援的 LiDAR 感測器。*

旋轉式 LiDAR 能看見四周，適合點雲定位（NDT）。固態 LiDAR 只能看見前方，但點密度較高。各型號支援的功能，參閱[感測器能力對照表](./sensor-capability-matrix.md)。

## 5G/LTE 通訊

Ataya Harmony 套件已在國立臺灣大學 NEWSLab 部署於車輛上。

| 零件 | 角色 |
|---|---|
| Ataya Harmony 5G Core Network Kit | 核心網路，裝在 28 英吋行李箱中 |
| Askey 5G Sub-6 Indoor Small Cell | 基地台，連接到核心網路 |
| MOXA CCG-1500 系列閘道器 | 車上的 5G 路由器 |

*表 3. 5G/LTE 零件。*

規格與報價在 [Ataya 的網站](https://www.ataya.io/)。要查詢你所在地區可用的頻段，請搜尋 [Spectrum Monitoring 資料庫](https://www.spectrummonitoring.com/frequencies.php)。安裝方式在 [5G/LTE 部署](../networking/5g-deployment.md)說明。

## 採購

你可以向 Hennes Co. 訂購車輛，並加購選配零件。請在他們的 [Robot Kingdom](https://robotkingdom.com.tw/contact/) 網站索取報價。由於運送限制，電池不包含在內：請在當地購買。LiDAR 與 5G 零件請洽詢你當地的代理商。
