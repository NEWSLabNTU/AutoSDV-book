<!--
Translation Metadata:
- Source file: overview.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# AutoSDV 架構

AutoSDV 就是把開源自動駕駛堆疊 Autoware 裝到一台 1:10 的車上。三個概念能解釋本書大部分的內容：軟體分成數個 **層次**；駕駛系統是 Autoware 由組件構成的 **管線**；而一個 **啟動檔** 為某台車把這條管線組裝起來。

## 軟體層次

![AutoSDV 機器上的四個軟體層次](../figures/diagrams/layers.webp)

只有最上層是在你的機器上建置的：Autoware 以預先建置的 Debian 套件安裝在 `/opt/autoware/1.5.0`，而 AutoSDV 自己的套件（啟動檔、感測器套件、車輛介面、各車設定）是一個以 `just build` 建置的 colcon 工作空間。[環境設定](environment.md)說明終端機如何找到這四個層次。

## Autoware 管線

![AutoSDV 所執行的 Autoware 管線](../figures/diagrams/pipeline.webp)

每個方塊都是一個 Autoware **組件**，也就是位於同一個主題命名空間（`/sensing`、`/localization`、`/perception`、`/planning`、`/control`、`/vehicle`）底下的一群節點。資料由左往右流動，從感測器一路到馬達與轉向命令。**地圖** 供應定位、感知與規劃，而 **車輛介面** 把量測到的速度與轉向回報回來。

AutoSDV 自己的程式碼位於兩端：感測器套件（各款 LiDAR 與 ZED 相機的驅動程式及其安裝位置）與車輛介面（ESC 與轉向伺服的 PWM 驅動程式）。兩者之間執行的是 Autoware 的組件，採用適合小型車的設定。[Autoware 管線與主題名稱](autoware-conventions.md)會從這張圖讀出主題名稱、座標系與訊息型別。

## 啟動進入點

![just launch 啟動的內容：autosdv.launch.yaml 的 include 樹](../figures/diagrams/launch-tree.webp)

`just launch vehicle_id:=my_car` 執行 `autosdv.launch.yaml`，它載入該車的預設組態（因此每台車都選到自己的感測器），接著是感知與定位的預設組態，然後每個組件一個 include；命令列可以覆寫任何預設值。[啟動檔](launch-files.md)逐步走過這棵樹，而[設定的解析順序](../guides/customizing/settings.md)說明一項設定可能來自哪些地方。

## 延伸閱讀

初次接觸 ROS 2？先從 [ROS 2 Humble 教學](https://docs.ros.org/en/humble/Tutorials.html)
開始，接著是[教學 7](../tutorial/07-ros2-instrumenting-a-drive.md)。要一步一步學習
AutoSDV，請跟著[教學](../tutorial/00-what-you-will-build.md)。
