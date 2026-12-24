<!--
Translation Metadata:
- Source file: 10-lidar-camera-calibration.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 10. LiDAR 與相機校正

找出相機相對於 LiDAR 的位置（也就是 *外參* 校正）：讓兩個感測器都看到一塊校正板，用 [LCTK](https://github.com/NEWSLabNTU/LCTK) 求解，再把結果寫入車輛的感測器套件。然後量測答案有多大程度取決於校正板位置的數量。

| | |
|---|---|
| **你需要** | 一台配備 ZED X Mini 與 LiDAR（Robin-W 或 VLP-16）的 AutoSDV 車輛；一塊 600 mm 的實心校正板與其 ArUco 圖紙；一個負責拿校正板的人；一台裝有 Ubuntu 22.04 與 ROS 2 Humble、供 LCTK 使用的筆電 |
| **時間** | 在車上錄製 30 分鐘；在桌前數小時 |
| **先備內容** | [教學 8](08-bring-up-sensors.md)、[執行時檢視](../concepts/inspecting.md)、[相機](../guides/sensor-integration/camera.md)、[LiDAR](../guides/sensor-integration/lidar.md) |

## 校正目標與座標系

每個感測器相對於 `sensor_kit_base_link` 的姿態存放在該車的 `sensor_kit_calibration.yaml` 中，並發佈在 `/tf_static` 上。LiDAR 的姿態是已知的；相機的姿態在這裡量測。LCTK 求解的是從 **LiDAR 座標** 到 **相機光學座標系** 的轉換；把它與 LiDAR 的姿態以及 ZED 從安裝座標系到光學座標系的固定偏移組合起來，就得到 YAML 所需的 camera link 姿態。

![座標系樹：sensor_kit_base_link 連到 LiDAR 座標系（姿態已知）與 zedxm_camera_link（計算得出），再經由固定的 ZED 偏移連到光學座標系，以及 LCTK 求得的 LiDAR 到相機光學座標系的結果；三軸圖示顯示 camera link 為 x 向前、z 向上，光學座標系為 z 向前、x 向右、y 向下](../figures/diagrams/calib-frames.webp)

*實線邊是 TF 的父子關係；虛線邊是校正的約束，不是 TF 的父座標系。*

**camera link** 遵循 ROS 的 x 向前、z 向上慣例；**光學座標系** 則是 z 沿著光軸、x 向右、y 向下。混淆兩者會產生一個差了 90° 旋轉、在單張影像中看起來幾乎正確的校正。

## 步驟 0：LCTK 安裝

在你自己的電腦上，依照 LCTK 的[安裝指南](https://github.com/NEWSLabNTU/LCTK/blob/main/book/src/user-guide/installation.md)：

```bash
git clone --recurse-submodules https://github.com/NEWSLabNTU/LCTK.git ~/LCTK
cd ~/LCTK
./setup.sh            # 檢視計畫；它會安裝套件並要求 sudo
just build            # 不是直接執行 colcon build
just check sample3-hollow-velodyne && just demo     # 範例錄製檔，從頭到尾
```

demo 的狀態頁面在 <http://localhost:8000>，輔助擷取的檢視頁面在 <http://localhost:8080>。在每個新的 LCTK 終端機中執行：`cd ~/LCTK && source install/setup.bash`。

## 步驟 1：僅啟動感測器

在車上只啟動感測器與車輛描述，做法與[教學 8 的步驟 3](08-bring-up-sensors.md#步驟-3僅啟動感測器)相同：

```bash
cd ~/AutoSDV
just launch "vehicle_id:=my_car launch_system:=false launch_map:=false \
  launch_localization:=false launch_perception:=false launch_planning:=false \
  launch_control:=false launch_system_monitor:=false"
```

`my_car` 是你這台車的實例資料夾；請見[感測器啟動](08-bring-up-sensors.md)或[在車上執行](../running/on-the-vehicle.md)。

保持 `launch_vehicle` 開啟；它負責發佈 `/tf_static`。

### 主題與座標系

在第二個終端機中，找出輸入並讀取它們的座標系：

```bash
ros2 topic list -t | grep -E 'sensing/(lidar|camera)'
ros2 topic echo <cloud-topic> --once --field header.frame_id
ros2 topic echo <camera-info-topic> --once
```

| 輸入 | 型別 | 檢查 |
|---|---|---|
| LiDAR 點雲 | `sensor_msgs/msg/PointCloud2` | 位於 **LiDAR 自己的座標系**（不是 `base_link`），以及它的頻率 |
| 相機影像 | `sensor_msgs/msg/Image` 或 `CompressedImage` | 編碼、解析度、座標系 ID |
| CameraInfo | `sensor_msgs/msg/CameraInfo` | 與影像屬於 **同一個串流**：K、畸變模型與 D |
| 靜態 TF | `/tf_static` | 連接 LiDAR 座標系與 `sensor_kit_base_link` |

不要使用 `/sensing/lidar/concatenated/pointcloud`：它已經在 `base_link` 中，對它做校正解的是另一條轉換鏈。在 RViz 中檢查點雲會更新、影像可以辨識，而且你能依軸向認出 LiDAR 座標系與相機光學座標系。

## 步驟 2：校正板資料錄製

![相機看到的校正板，近距離](../figures/labs/lab1/board-near.webp)

*車上相機看到的近距離校正板。遠距離的位置在影像中佔的面積較小，但對旋轉的約束較好；一組好的資料兩者都有，並涵蓋整個共同視野。*

**擺放位置（Board Placement）** 是校正板一個獨特的位置與平面朝向。移動它，或繞垂直軸轉動它，就會形成新的擺放位置；保持不動更久，或在它自己的平面內旋轉，則不會。

1. **規劃九個位置**，排成 3 × 3（近、中、遠三種距離各有左、中、右），全部都在兩個感測器共同的視野內。
2. **在每個位置**，讓校正板正對相機，再嘗試繞垂直軸的 **另外兩個偏航角**。
3. **保持不動**，每個朝向最多 10 秒。手不要碰到 ArUco 圖紙與板面；避免動態模糊、反光與遮擋。
4. **錄製一次背景暖機**：校正板位於 LiDAR 視野之外且場景靜止，至少 2 秒，*而且* 至少達到偵測器的暖機幀數（solid-600 預設組態為 20 幀）。偵測器會從中學習空場景。

```bash
ros2 bag record -o ~/calib/bag01 \
  <lidar-cloud-topic> <image-topic> <camera-info-topic> /tf /tf_static
```

即使影像是壓縮的，也要錄製 CameraInfo。以 Ctrl-C 停止，讓 bag 正確收尾。不同 bag 之間不要改變感測器的安裝或相機設定，也絕對不要混用不同車輛的 bag。

![相機看到的校正板，遠距離](../figures/labs/lab1/board-far.webp)

*同一塊校正板位於遠距離位置。*

## 步驟 3：錄製檔驗證

```bash
ros2 bag info ~/calib/bag01
```

檢查每個主題都有訊息。然後 **停止即時的感測器啟動**（即時與錄製的訊息會混在一起），並重播到 RViz：每個位置與偏航角都應該出現，並帶有 CameraInfo 與 TF。

## 步驟 4：LCTK 工作階段設定

儲存 `~/calib/session/session.yaml`，並填入你的 bag 的主題：

```yaml
name: autosdv-calib
description: ZED X Mini to LiDAR, nine positions

data:
  kind: live          # 只有 ROS 圖；bag 另外播放

devices:
  lidars:
    top:
      pointcloud_topic: /sensing/lidar/iv_points   # Robin-W；請確認你的主題
  cameras:
    front:
      image_topic: /sensing/camera/zedxm/left/color/rect/image  # 請確認你的主題

markers:
  calibration_board:
    target_config: $(find-pkg-share lctk_launch)/config/targets/solid_600_aruco_1_v1.json5
    detector_config: $(find-pkg-share lctk_launch)/config/board/solid_600/robin.json5   # VLP-16 請用 velodyne.json5
    pairs:
      - [top, front]

sync:
  tolerance_ms: 50
  queue_size: 100
  drop_policy: reject_new

assisted:
  review_archive_path: $(session-dir)/out/detections.json
```

LCTK 會把影像主題的最後一段換成 `camera_info` 來推導 CameraInfo 主題（`…/left/color/rect/camera_info`，即 ZED wrapper 所發佈的）；如果你的錄製檔不同，請橋接或重新對應它。請使用 **左側** 串流，因為步驟 7 中的 ZED 偏移是左相機的。對於壓縮的錄製檔，`image_topic` 是下一步中橋接的 **原始輸出**。感測器的 `qos` 保持不設定：預設的 BEST_EFFORT 訂閱可以接收任一種可靠性的發佈者。

```bash
just check ~/calib/session
```

`just check` 驗證的是工作階段設定，不是 bag：請自行把它的主題與 `ros2 bag info` 比對。

## 步驟 5：輔助校正

**偵測配對（Detection Pair）** 是相機與 LiDAR 對校正板的一組同步偵測；**擷取（Capture）** 則是 LCTK 保留下來的偵測配對，條件是校正板靜止得夠久而且是新的擺放位置。使用三個終端機，依下列順序：

```bash
# 1：校正的 ROS 圖
just solver_mode=assisted enable_judge=false enable_overlay=true run ~/calib/session

# 2：僅限壓縮的錄製檔：解壓縮到工作階段的原始主題
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=<recorded-compressed-topic> -r out:=<session-image-topic>

# 3：bag，先播背景暖機
ros2 bag play ~/calib/bag01
```

ROS 圖執行期間，擷取會跨 bag 累積；一次只播放一個 bag。**每次重新啟動 ROS 圖時，都要先重播暖機片段。**

開啟 <http://localhost:8080>。檢視每筆擷取，並移除模糊、被遮擋或處於移動過渡中的擷取。在 LCTK 的 RViz 中，疊圖會把 LiDAR 點投影到影像上；隨著擺放位置累積，校正板的邊緣應該對得越來越準。

!!! warning "檢視頁面沒有身分驗證"
    它預設監聽 `127.0.0.1`。不要把它暴露在不受信任的網路上：任何連得到它的人都可以檢視擷取、載入封存檔並觸發匯出。

## 步驟 6：結果儲存

停止播放，等到擷取數不再改變，然後選擇 **Export archive…**。偵測封存檔（`out/detections.json`）包含擷取，以及 `transform.rvec`／`transform.tvec` 中求得的轉換（弧度與公尺，從 LiDAR 座標到相機光學座標系）。請把它與 bag 連同你所使用的 LCTK commit 一起保存。不要手動編輯或反轉封存檔。

## 步驟 7：相機姿態匯出至 AutoSDV

每台車的感測器姿態都存放在它自己的檔案中：

```
src/param/autoware_individual_params/individual_params/config/<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml
```

LiDAR 的項目（`robin_w`、`vlp16`……）必須已經正確；相機的項目是 `zedxm_camera_link`。LCTK 的匯出工具會組合 LiDAR 姿態、封存檔的轉換與 ZED 光學偏移，並且只更新該項目。先預覽：

```bash
ros2 run lctk_autoware_export export \
  --detections ~/calib/session/out/detections.json \
  --target ~/AutoSDV/src/param/autoware_individual_params/individual_params/config/my_car/autosdv_sensor_kit/sensor_kit_calibration.yaml \
  --camera-frame zedxm_camera_link \
  --lidar-frame robin_w \
  --dry-run
```

然後不加 `--dry-run` 再執行一次；第一次寫入時，它會保留 YAML 的 `.bak`。`individual_params` 是一個子模組：請先在其中提交並推送，再更新釘選的版本（[子模組同步順序](../guides/customizing/index.md#子模組推送順序)）。

??? note "自己計算組合"
    以封存檔中的 $T_{\text{opt}\leftarrow\text{lidar}}$（Rodrigues `rvec`、`tvec`）、YAML 中的 $T_{\text{base}\leftarrow\text{lidar}}$，以及 ZED 固定的 $T_{\text{link}\leftarrow\text{opt}}$：

    $$
    T_{\text{base}\leftarrow\text{link}} =
    T_{\text{base}\leftarrow\text{lidar}}\;
    T_{\text{opt}\leftarrow\text{lidar}}^{-1}\;
    T_{\text{link}\leftarrow\text{opt}}^{-1}
    $$

    對於 ZED X Mini 的左側串流，`zedxm_left_camera_frame_optical` 相對於 `zedxm_camera_link` 為 x −0.010、y 0.025、z 0.016 m，roll −π/2、pitch 0、yaw −π/2（取自 ZED wrapper 的 `zed_macro.urdf.xacro`）。如果點雲的座標系不是 YAML 中的 LiDAR link，請從錄製的 TF 納入兩者之間的轉換。x、y、z 以公尺填寫，roll、pitch、yaw 以弧度填寫，並與匯出工具的預覽比較。

## 步驟 8：TF 驗證

重新建置，讓已安裝的 YAML 就是編輯過的那一份，依照步驟 1 啟動堆疊（在車上，或在你的電腦上關閉感測），並查詢 TF：

```bash
just build
ros2 run tf2_ros tf2_echo sensor_kit_base_link zedxm_camera_link
```

結果應該與 YAML 相符（等價的朝向可能印出不同的歐拉角）。在 RViz 中以 `sensor_kit_base_link` 為固定座標系，加入帶有名稱與軸向的 TF 顯示項，相機的軸向應該指向相機所朝的方向。這驗證的是設定，而不是準確度；步驟 9 會量測後者。

## 步驟 9：實驗：擺放位置的數量

由少數擺放位置得到的轉換是約束不足，而不是錯得很明顯。請量測這個影響：

1. 把完整的資料存成 `detections_all.json`，然後在檢視頁面中以整個擺放位置（連同其所有擷取）為單位，依序刪減到 **六個**、**四個**、**兩個** 與 **一個** 分布良好的擺放位置，每次在估計值重新計算完成後匯出。**Load archive…** 可以還原完整的資料。
2. 用同一套裝置與不同的擺放位置錄製一組 **保留資料**，從不用於求解。
3. 對每個候選結果，用它的轉換把保留資料中校正板的每個角點 $\mathbf{p}_l$（LiDAR 座標）投影到影像，並與相機的偵測比較，計算以像素計的 RMS，**每個擺放位置權重相同**：

$$
\mathbf{p}_c = R\,\mathbf{p}_l + \mathbf{t},\qquad
\begin{bmatrix}u\\v\\1\end{bmatrix} \propto K\,\mathbf{p}_c,\qquad
e = \left\lVert (u,v) - (u^{*},v^{*}) \right\rVert
$$

其中 $R$、$\mathbf{t}$ 是候選結果的旋轉與平移，$K$ 是相機矩陣，$(u^{*}, v^{*})$ 是偵測到的角點。LCTK 的[外參驗證指南](https://github.com/NEWSLabNTU/LCTK/blob/main/book/src/user-guide/extrinsic-validation.md)規定了這樣的評估程式。請在查看誤差之前凍結每個候選結果；較低的誤差只能在該組資料上為候選結果排序，不能證明某個校正是正確的。偏航角的多樣性、遠近涵蓋與視野涵蓋也可以用相同方式比較。

## 疑難排解

| 症狀 | 原因或處理方式 |
|---|---|
| LiDAR 偵測不到校正板 | 重新啟動 ROS 圖之後沒有先重播背景暖機，或暖機太短；校正板超出 LiDAR 的範圍或角度太斜 |
| 相機偵測不到 | ArUco 圖紙被手遮住、反光、動態模糊；目標定義錯誤 |
| 有偵測但沒有擷取 | 校正板靜止得不夠久，或擺放位置不是新的；輔助模式會拒絕重複的位置 |
| 估計值差了約 90° | 手動組合時混淆了 camera link 與它的光學座標系 |
| 疊圖有固定的偏移 | 點雲的座標系不是 YAML 中的 LiDAR link（位於 `base_link` 的前處理點雲） |
| CameraInfo 不相符 | 影像與 CameraInfo 來自不同的串流或解析度；LCTK 是由影像主題推導出 CameraInfo 主題的 |
| ROS 圖中沒有資料 | 即時的驅動程式仍與 bag 同時執行，或以 RELIABLE 訂閱 BEST_EFFORT 的發佈者 |
| TF 仍顯示舊的姿態 | 編輯 YAML 後沒有重新建置或重新啟動堆疊；檢查 `ros2 pkg prefix --share individual_params` 底下已安裝的檔案 |
