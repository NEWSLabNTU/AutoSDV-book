<!--
Translation Metadata:
- Source file: wiring-diagrams.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 配線圖

車上的每一條電氣連接：訊號、電源，以及 Jetson 的 40 針腳排針。零件列在[核心組件](./core-components.md)。這些圖由本書儲存庫中的原始檔產生（`just diagrams`）。

!!! warning "更動任何配線之前，先斷開兩顆電池"

## 訊號與資料

![訊號與資料：感測器進入 Jetson](../../figures/wiring/overview-data.svg)

![訊號與資料：Jetson 輸出到馬達與轉向](../../figures/wiring/overview-drive.svg)

| 連結 | 起點 | 終點 | 傳送內容 |
|---|---|---|---|
| GMSL2 | ZED X Mini | ZED Link 擷取卡 | 立體影像、相機的 IMU 資料，以及相機的電源 |
| Samtec CSI | ZED Link | Jetson AGX Orin（底面） | 相機資料 |
| Ethernet | LiDAR | Jetson | 點雲 |
| USB | 5G 路由器（選配） | Jetson，經由 USB 轉 Ethernet 轉接器 | 上行連線 |
| USB | GNSS 接收器（選配） | Jetson | 定位結果，以及接收器的電源；它的 PPS 輸出沒有接線 |
| GPIO | KY-003 霍爾感測器 | Jetson 排針腳位 16 | 每顆磁鐵一個低電位脈衝 |
| I2C 匯流排 7 | Jetson 排針腳位 3 與 5 | PCA9685 | PWM 命令 |
| PWM | PCA9685 通道 0 與 1 | 切換開關 | Orin 的油門與轉向脈衝 |
| PWM | RC 接收器 | 切換開關 | 遙控器的油門與轉向脈衝 |
| PWM | 切換開關 | 馬達 ESC、轉向伺服 | 開關所選擇的來源 |
| 三相 | 馬達 ESC | 無刷馬達 | 馬達電流 |

切換開關決定由誰駕駛：經由 PCA9685 的 Orin，或經由接收器的遙控器。Orin 不會得知是哪一個。

## 電源

![電源：動力電池](../../figures/wiring/power-drive.svg)

![電源：電腦與感測器電池](../../figures/wiring/power-computer.svg)

兩顆電池分別供電給兩個獨立的部分。兩者只有訊號地相連，而且任一電池都不會替另一顆充電或供電。

| 電源軌 | 來源 | 負載 |
|---|---|---|
| 22.2 V | 上層電池（6S LiPo），經由上層電源開關 | DC-DC 轉換器 |
| 12 V | DC-DC 轉換器 | Jetson AGX Orin（DC 插孔）、ZED Link、LiDAR、5G 路由器 |
| 11.1 V | 下層電池（3S LiPo），經由動力系統開關 | 馬達 ESC |
| 6 V | ESC 內建的 BEC，經由它的接收器導線 | RC 接收器、轉向伺服 |
| 5 V | Jetson 排針腳位 2 與 4 | KY-003、PCA9685 邏輯電路 |

每顆電池都有一個 XT60 電源插頭與一個 JST-XH 平衡插頭。平衡插頭上的電池電壓監視器會在電壓過低時發出警報聲。

## Jetson AGX Orin 40 針腳排針

![40 針腳排針](../../figures/wiring/orin-header.svg)

腳位編號採用 BOARD 編號，也就是 `velocity_report.yaml` 與 Jetson.GPIO 所使用的編號。面對排針時，腳位 1 在右上角，在載板上以白色三角形標示。奇數腳位沿著上排排列。腳位名稱採用 NVIDIA 載板規格書中的名稱。

| 裝置 | 標示 | 腳位 | 腳位 | 標示 | 裝置 |
|---|---|---|---|---|---|
| | 3.3V | 1 | 2 | 5.0V | KY-003 |
| PCA9685 | I2C5_DAT（I2C 匯流排 7） | 3 | 4 | 5.0V | PCA9685 |
| PCA9685 | I2C5_CLK（I2C 匯流排 7） | 5 | 6 | GND | PCA9685 |
| | MCLK05 | 7 | 8 | UART1_TX | |
| | GND | 9 | 10 | UART1_RX | |
| | UART1_RTS | 11 | 12 | I2S2_CLK | |
| | GPIO32 | 13 | 14 | GND | KY-003 |
| | GPIO27 (PWM) | 15 | 16 | GPIO08 | KY-003 |
| | 3.3V | 17 | 18 | GPIO35 (PWM) | |
| | SPI1_MOSI | 19 | 20 | GND | |
| | SPI1_MISO | 21 | 22 | GPIO17 | |
| | SPI1_SCK | 23 | 24 | SPI1_CS0_N | |
| | GND | 25 | 26 | SPI1_CS1_N | |
| | I2C2_DAT（I2C 匯流排 1） | 27 | 28 | I2C2_CLK（I2C 匯流排 1） | |
| | CAN0_DIN | 29 | 30 | GND | |
| | CAN0_DOUT | 31 | 32 | GPIO09 | |
| | CAN1_DOUT | 33 | 34 | GND | |
| | I2S_FS | 35 | 36 | UART1_CTS | |
| | CAN1_DIN | 37 | 38 | I2S_SDIN | |
| | GND | 39 | 40 | I2S_SDOUT | |

完整的腳位配置在 NVIDIA 的[硬體配置頁面](https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/hardware_layout.html)。

## 感測器連接

### LiDAR

一次只裝一個 LiDAR，接在 Jetson 的 Ethernet 埠上，由 12 V 電源軌供電。位址在[感測器能力對照表](./sensor-capability-matrix.md#lidar-硬體)。隨附設定所預期的 UDP 埠：

| 型號 | UDP 埠 | 時間同步 |
|---|---|---|
| Velodyne VLP-32C、VLP-16 | 2368（資料）、2369（GNSS） | 選配的 PPS 輸入 |
| Seyond Robin-W | 8010 | PTP (IEEE 1588) |

### 霍爾感測器

| KY-003 | Jetson 排針 |
|---|---|
| + | 腳位 2（5 V） |
| - | 腳位 14（GND） |
| S | 腳位 16（GPIO08） |

使用 5 V 時，模組的上拉電阻會讓訊號腳位承受 5 V，而該腳位是 3.3 V 輸入。請加上 10 kΩ / 20 kΩ 分壓器，或把上拉改接到 3.3 V。

## 馬達與轉向連接

### PCA9685 PWM 驅動器

| PCA9685 | 連接到 |
|---|---|
| VCC | Jetson 腳位 4（5 V） |
| GND | Jetson 腳位 6 |
| SDA | Jetson 腳位 3（I2C5_DAT，匯流排 7） |
| SCL | Jetson 腳位 5（I2C5_CLK，匯流排 7） |
| V+ | 未使用：這塊板子只傳送訊號 |
| 通道 0 | 馬達 ESC，經由切換開關 |
| 通道 1 | 轉向伺服，經由切換開關 |
| 通道 2 到 15 | 空閒 |

這塊板子、ESC 與伺服的電氣特性在[硬體細節](../../guides/vehicle-control/hardware.md)。

### ESC 與伺服

| 導線 | 連接到 |
|---|---|
| ESC 電池輸入 | 下層電池，經由動力系統開關 |
| ESC 訊號 | 切換開關（油門） |
| ESC 接收器導線，6 V | RC 接收器與轉向伺服的供電 |
| ESC 相線（3 條） | 無刷馬達 |
| 伺服訊號（白） | 切換開關（轉向） |
| 伺服電源（紅） | 來自 ESC 的 BEC 的 6 V |
| 伺服接地（黑） | 共用接地 |

## 5G 路由器連接

選配的 5G 路由器由 DC-DC 轉換器供應 12 V，最大 2 A。它的 Ethernet 埠經由 USB 轉 Ethernet 轉接器連到 Jetson。參閱 [5G/LTE 部署](../networking/5g-deployment.md)。

## 配線實務

- 動力電池最後連接，最先斷開。
- 開啟電源之前先檢查極性。
- 兩顆電池的導線與馬達相線，都要使用額定電流足夠的電線。動力側的電流約為 10 A 到 30 A，伺服最高 1.5 A。
- 在電池導線上安裝保險絲，額定值約比預期的最大電流高 10%。
- 讓霍爾感測器的線與其他訊號線遠離馬達與 ESC 的導線。超過 30 cm 的訊號線請使用屏蔽線。
- 使用合適的連接器，並以熱縮套管絕緣每個接點。

## 相關頁面

- [車輛組裝](../../getting-started/hardware-assembly.md)：機械組裝
- [核心組件](./core-components.md)：零件清單
