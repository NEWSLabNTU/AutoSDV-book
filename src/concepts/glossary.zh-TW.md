<!--
Translation Metadata:
- Source file: glossary.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 詞彙表

本書所用的術語。

## 軟體與環境

**Workspace（工作空間）**：一個 `src/` 底下放著 ROS 2 套件的目錄，由 colcon
建置成 `build/` 與 `install/`，例如 AutoSDV 的儲存庫根目錄。

**Package（套件）**：ROS 2 安裝與尋找東西的單位；啟動檔的定址方式是
`<package> <file>`。

**Overlay / underlay（覆蓋層／底層）**：每個 `source …/setup.bash` 都在已載入的
環境（它的 underlay）之上加一個 overlay。AutoSDV 覆蓋 Autoware，Autoware 覆蓋
ROS 2（[環境設定](./environment.md)）。

**colcon**：建置工具，由 `just build` 包裝。

**rosdep**：安裝套件所宣告的系統與 ROS 相依項，所以 AutoSDV 沒有個別驅動程式的
`apt install` 步驟。

**direnv**：在你進入目錄時從 `.envrc` 載入環境；是那兩行 `source` 的便利包裝。

## 啟動

**Launch file（啟動檔）**：以參數與重新對應啟動節點、並 include 其他啟動檔的
YAML、XML 或 Python 檔案。

**Launch argument（啟動參數）**：啟動檔的輸入，`name:=value`；永遠是字串，啟動檔
求值完就消失。

**Parameter（節點參數）**：執行中節點的具名值，以 `ros2 param get` 讀取。

**Substitution（替換）**：在啟動求值期間計算出的值：`$(var x)`、
`$(find-pkg-share pkg)`、`$(env NAME default)`、`$(eval "...")`。

**Preset（預設組態）**：只含參數預設值、以名稱選取的啟動檔（感知與定位）。

**Composable node（可組合節點）**：載入到共用行程的節點，因此訊息在行程內傳遞。

**Component container（組件容器）**：承載可組合節點的行程；以 PID 而非行程群組
殺掉啟動器，會讓它們變成孤兒。

**`play_launch`**：AutoSDV 自己的啟動執行器，`ros2 launch` 的直接替代品，提供
行程群組關閉、網頁介面與監控（[何時退回官方作法](../tutorial/06-play-launch.md)）。

## 訊息傳遞

**Node（節點）**：ROS 圖中的行程（或可組合節點）。

**Topic（主題）**：具名的通道；發佈者寫入，訂閱者讀取。

**QoS**：Quality of Service，決定發佈者與訂閱者是否連上的端點政策；`RELIABLE` 的
訂閱者收不到 `BEST_EFFORT` 發佈者的東西（[執行時檢視](./inspecting.md)）。

**TF**：座標系構成的樹；`/tf` 承載會變動的轉換，`/tf_static` 承載固定的。

**rosbag**：主題流量的錄製，以 `ros2 bag play` 重播，堆疊跑在模擬時間上時要加
`--clock`。

## 車輛狀態

**Pose（姿態）**：位置與朝向，通常指車輛在 `map` 座標系中的姿態。

**Twist**：線速度與角速度，與姿態分開估計；`localization_preset` 選擇其來源。

**Odometry（里程計）**：由輪子轉動與 IMU 積分出的運動；平滑且局部準確，但會無界
漂移。

**`base_link`**：車體座標系，位於後軸中心；感測器座標系都相對於它。

## 定位

**NDT**：Normal Distributions Transform；把 3D 掃描與以高斯網格表示的點雲地圖匹配。
AutoSDV 的預設是 `cuda_ndt`（GPU），以 `ndt`（CPU）為備援。

**MCL**：Monte Carlo Localization；以粒子濾波器將 2D `LaserScan` 與佔據網格匹配。

**PCD**：Point Cloud Data，NDT 3D 地圖的檔案格式。

**Occupancy grid（佔據網格）**：MCL 的 2D 地圖，由自由／被佔據／未知格子構成：一張
`.pgm` 影像加上記錄解析度與原點的 `.yaml`。

**lanelet2**：道路網地圖格式（車道、停止線、交通規則），供規劃使用，感知也用它過濾；
儲存為 `lanelet2_map.osm`。

**NVTL**：Nearest Voxel Transformation Likelihood，NDT 對掃描與地圖匹配程度的分數；
低表示不良。

**TP**：Transformation Probability，NDT 的另一個匹配分數。

**收斂門檻（convergence gate）**：NVTL 的門檻值，低於它匹配器就把該掃描判為未收斂
而丟棄，碰到 `max_iterations` 的幀也一樣；這些幀不會發佈姿態。

**GLIM**：建立點雲地圖的 LiDAR 慣性 SLAM 套件，保留可再編輯的 dump（因子圖、
submap、軌跡），而不只是一團點雲。

**迴路閉合（loop closure）**：認出重訪的地點，並修正其間累積的漂移；屬於建圖的問題，
受限的視野會讓它變難。

## 感測與感知

**Deskew（去畸變）**：修正掃描期間車輛運動造成的失真；需要每個點的時間偏移量，
而不是每個 LiDAR 驅動程式都提供。

**Ring（環）**：旋轉式 LiDAR 中一條固定仰角的掃描線，抽取出來就能從 3D 感測器產生
2D `LaserScan`。

**Voxel grid（體素網格）**：每個 3D 網格單元只保留一個點的降採樣方式。

**CenterPoint**：AutoSDV 所執行的 LiDAR 3D 物件偵測模型。

**TensorRT**：NVIDIA 的推論執行期；它把 `.onnx` 模型編譯成綁定 TensorRT 版本與
GPU 的 `.engine`，所以引擎無法預先建好再發佈。

**`cuda_blackboard`**：CUDA 管線各階段傳遞 GPU 指標的方式；它是行程內的，所以所有
CUDA 階段必須共用一個容器。

## 操作

**MRM**：Minimum Risk Manoeuvre，最小風險操作，系統安全停下的方式。

**舒適停車（comfortable stop）**：較溫和的 MRM，受控的減速，相對於緊急停車的最大
煞車力。

**診斷圖（diagnostic graph）**：Autoware 把各項健康檢查匯聚成單一判定的那棵樹，
由它決定何時需要 MRM。

**ODD**：Operational Design Domain，系統被設計來運作的條件。

**Planning simulator（路徑規劃模擬器）**：運動學車輛模型、沒有感測器；運作到規劃
與控制。

**Logging simulation（記錄重播模擬）**：錄製的感測器資料重播通過真實堆疊；也運作到
定位與感知。

**Mapless mode（無地圖模式）**：沒有地圖也沒有定位的室內運作。
