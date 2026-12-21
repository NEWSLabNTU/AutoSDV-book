<!--
Translation Metadata:
- Source file: overview.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# AutoSDV 架構

AutoSDV 就是把開源自動駕駛堆疊 Autoware 裝到一台 1:10 的車上。三個概念幾乎就能解釋本書其餘的所有內容：軟體分成數個 **層次**；駕駛系統是 Autoware 由多個組件構成的 **管線**；而一個 **啟動檔** 為某一台特定的車把這條管線組裝起來。

## 軟體層次

![AutoSDV 機器上的四個軟體層次](../figures/diagrams/layers.webp)

只有最上層是在你的機器上建置的。Autoware 以預先建置好的 Debian 套件形式安裝在 `/opt/autoware/1.5.0`，所以沒有 Autoware 原始碼樹需要編譯；AutoSDV 自己的套件（啟動檔、感測器套件、車輛介面、各車設定）則是一個 colcon 工作空間，由你用 `just build` 建置。終端機必須先知道這四個層次，才能執行任何東西：[環境設定](environment.md)說明做法，以及缺少每一層時會看到什麼。

## Autoware 管線

![AutoSDV 所執行的 Autoware 管線](../figures/diagrams/pipeline.webp)

每個方塊都是一個 Autoware **組件**，也就是位於同一個主題命名空間（`/sensing`、`/localization`、`/perception`、`/planning`、`/control`、`/vehicle`）底下的一群節點。資料由左往右流動：車輛感測環境、算出自己在哪裡、看見周圍有什麼、規劃一條軌跡，再把它轉換成馬達與轉向命令。有兩個迴路讓它閉合：**地圖** 供應定位、感知與規劃，而 **車輛介面** 把量測到的速度與轉向回報回來。

屬於 AutoSDV 自己的部分位於兩端。感測是 AutoSDV 的感測器套件（各款 LiDAR 與 ZED 相機的驅動程式，以及它們的安裝位置）；車輛介面是 AutoSDV 用於 ESC 與轉向伺服的 PWM 驅動程式。兩者之間執行的是 Autoware 自己的組件，並採用適合小型車的設定。[Autoware 管線與主題名稱](autoware-conventions.md)會從這張圖讀出主題名稱、座標系與訊息型別。

## 啟動進入點

![just launch 啟動的內容：autosdv.launch.yaml 的 include 樹](../figures/diagrams/launch-tree.webp)

`just launch vehicle_id:=car_b` 會以 `play_launch` 執行 `autosdv.launch.yaml`。它先從 `individual_params` 載入該車自己的預設組態，因此同一道指令在每台車上都會選到正確的感測器；接著載入感知與定位的預設組態；然後每個組件各有一個 include。沿途的每個預設值都可以在命令列上覆寫（`pose_source:=ndt`、`localization_preset:=indoor`、`launch_perception:=false`）。[啟動檔](launch-files.md)會追蹤一個參數如何穿過這棵樹，而[設定的解析順序](../guides/customizing/settings.md)說明一項設定可能來自哪些地方。

## 延伸閱讀

| 你想要 | 閱讀 |
|---|---|
| 一步一步學習這個系統，先在模擬中，再到車上 | [教學](../tutorial/00-what-you-will-build.md) |
| 查詢啟動參數、感測器、定位方法或節點參數 | [使用手冊](../running/on-the-vehicle.md) |
| 查看什麼正在執行，以及某個東西為什麼沒有動靜 | [執行時檢視](inspecting.md) |
| 為你自己的專案修改 AutoSDV | [開發者指南](../guides/customizing/index.md) |
| 學習 ROS 2 本身：節點、主題、QoS、啟動檔語法 | 官方的 [ROS 2 Humble 教學](https://docs.ros.org/en/humble/Tutorials.html)，接著是[教學 7](../tutorial/07-ros2-instrumenting-a-drive.md) |
