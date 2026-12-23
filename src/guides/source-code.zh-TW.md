<!--
Translation Metadata:
- Source file: source-code.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 原始碼說明

AutoSDV 遵循[超專案](https://en.wikibooks.org/wiki/Git/Submodules_and_Superprojects)慣例。它把套件依功能分類到各目錄，並以 Git 子模組的形式收錄驅動程式以及與其他專案共用的套件。它建構在 Autoware 之上，再加上本專案專屬的額外套件，組成一個大型的 ROS 工作空間。

你可以在此造訪 GitHub 儲存庫：

[https://github.com/NEWSLabNTU/AutoSDV](https://github.com/NEWSLabNTU/AutoSDV)。


| 目錄            | 功能                                                          |
|-----------------|---------------------------------------------------------------|
| `AutoSDV/`      |                                                               |
| `├── data/`     | 執行時使用或載入的資料檔案。                                  |
| `├── docker/`   | Docker 容器建置腳本。                                         |
| `├── scripts/`  | 用於設定、rosbag 管理與公用程式的輔助腳本。                   |
| `├── just/`     | recipe 群組（`just map`、`just bag`、`just sim` 等）。        |
| `├── setup/`    | 設定程式及其安裝腳本。                                        |
| `├── src/`      | 原始碼套件。                                                  |
| `├── justfile`  | 任務執行器的 recipe，用於建置、啟動、測試與其他常用指令。     |
| `├── setup.sh`  | 啟動設定程式。                                                |
| `└── README.md` | 介紹文件，讓你對專案有初步印象。                              |


## 原始碼套件分類

| 目錄                    | 功能                                       |
|-------------------------|--------------------------------------------|
| `AutoSDV/src/`          | Autoware 原始碼樹的入口。                  |
| `├── calibration/`      | 校正工具與公用程式。                       |
| `├── launcher/`         | 整個駕駛系統的啟動檔與設定。               |
| `├── localization/`     | 定位套件（NDT、CUDA NDT、MCL、ArUco）。    |
| `├── map/`              | 建圖、點雲與 lanelet 工具（`just map`）。  |
| `├── param/`            | 各車的值：校正、PWM 點、預設值。           |
| `├── perception/`       | 感知套件。                                 |
| `├── planning/`         | 速度限制、路徑點追隨器與其他規劃器。       |
| `├── sensing/`          | CUDA 點雲濾波器。                          |
| `├── sensor_component/` | 感測器驅動程式與感測資料處理器。           |
| `├── sensor_kit/`       | 感測器相關的參數與啟動檔。                 |
| `├── simulation/`       | RC 模擬器、車輛測試台、Car A 的數位分身。  |
| `├── system/`           | 系統執行時與監控組件。                     |
| `└── vehicle/`          | 車輛介面、實地校正與控制測試。             |


## 車輛介面套件

`AutoSDV/src/vehicle/autosdv_vehicle_launch/`

| 目錄                               | 功能                         |
|------------------------------------|------------------------------|
| `.../autosdv_vehicle_launch/`      |                              |
| `├── autosdv_vehicle_interface/`   | 動力系統控制及其狀態量測。   |
| `├── autosdv_vehicle_description/` | 尺寸、網格檔案與小型車的規劃數值。 |
| `└── autosdv_vehicle_launch/`      | 啟動車輛介面的啟動檔。       |


## 各車參數套件

[`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d) 存放各車之間不同的值，每個 `vehicle_id` 一個資料夾：

`AutoSDV/src/param/autoware_individual_params/individual_params/config/`

| 目錄                            | 功能                                         |
|---------------------------------|----------------------------------------------|
| `├── car_a/`, `car_b/`, `car_c/` | 實體車。                                    |
| `│   ├── autosdv.preset.yaml`    | 該車預設的感測器組合與模型。                 |
| `│   ├── autosdv_sensor_kit/`    | 感測器位置與 IMU 偏差。                      |
| `│   └── autosdv_vehicle/`       | PWM 點、轉向比例與速度控制器調校。           |
| `├── sim/`                       | 模擬車。                                     |
| `├── twin/`                      | Car A 的數位分身。                           |
| `└── default/`                   | 範本，以及 Autoware 範例感測器套件的值。     |


## 感測器相關套件

| 目錄                                          | 功能                       |
|-----------------------------------------------|----------------------------|
| `AutoSDV/src/`                                |                            |
| `├── sensor_component/`                       | 感測器驅動程式與預處理器。 |
| `└── sensor_kit/`                             |                            |
| `    └── autosdv_sensor_kit_launch/`          |                            |
| `        ├── autosdv_sensor_kit_description/` | 各感測器的座標。           |
| `        └── autosdv_sensor_kit_launch/`      | 感測器的額外啟動檔。       |
