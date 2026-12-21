<!--
Translation Metadata:
- Source file: 10-lidar-camera-calibration.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 10. LiDAR 與相機校正

找出相機相對於 LiDAR 的位置（也就是 *外參* 校正）：讓兩個感測器都看到一塊校正板，用 [LCTK](https://github.com/NEWSLabNTU/LCTK) 求解，再把結果寫入車輛的感測器套件，讓整個堆疊都使用它。然後量測答案有多大程度取決於你給了它多少個校正板位置。

| | |
|---|---|
| **你將會** | 在車上錄製一組校正資料、對 bag 執行 LCTK 的輔助校正、把相機的姿態匯出到 AutoSDV 的感測器套件 YAML、在 TF 中驗證它，並比較以較少擺放位置得到的校正結果 |
| **你需要** | 一台配備 ZED X Mini 與 LiDAR（Robin-W 或 VLP-16）的 AutoSDV 車輛；一塊 600 mm 的實心校正板與其 ArUco 圖紙；一個負責拿校正板的人；一台裝有 Ubuntu 22.04 與 ROS 2 Humble、供 LCTK 使用的筆電 |
| **時間** | 在車上錄製 30 分鐘；在桌前數小時 |
| **先備內容** | [教學 8](08-bring-up-sensors.md)、[執行時檢視](../concepts/inspecting.md)、[相機](../guides/sensor-integration/camera.md)、[LiDAR](../guides/sensor-integration/lidar.md) |

## 校正目標與座標系

AutoSDV 中的每個感測器都有一個相對於 `sensor_kit_base_link` 的姿態，存放在該車的 `sensor_kit_calibration.yaml` 中，並發佈在 `/tf_static` 上。LiDAR 的姿態是已知的；相機的姿態則是本章要量測的。LCTK 求解的轉換會把 **LiDAR 座標** 中的點轉到 **相機的光學座標系**。把它與 LiDAR 的姿態，以及 ZED 從安裝座標系到光學座標系的固定偏移組合起來，就得到 camera link 的姿態，也就是 YAML 所需要的數值。

![座標系樹：sensor_kit_base_link 連到 LiDAR 座標系（姿態已知）與 zedxm_camera_link（計算得出），再經由固定的 ZED 偏移連到光學座標系，以及 LCTK 求得的 LiDAR 到相機光學座標系的結果；三軸圖示顯示 camera link 為 x 向前、z 向上，光學座標系為 z 向前、x 向右、y 向下](../figures/diagrams/calib-frames.webp)

*實線邊是 TF 的父子關係；虛線邊是校正的約束，不是 TF 的父座標系。*

**camera link** 與它的 **光學座標系** 不能互換：link 遵循 ROS 的 x 向前、z 向上慣例；光學座標系則是 z 沿著光軸、x 向右、y 向下。混淆兩者會產生一個差了 90° 旋轉的錯誤校正，而它在單張影像中看起來幾乎是對的。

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

在車上啟動感測器與車輛描述（它會發佈 `/tf_static`），除此之外什麼都不啟動，做法與[教學 8 的步驟 3](08-bring-up-sensors.md#步驟-3僅啟動感測器)完全相同：

```bash
cd ~/AutoSDV
just launch "vehicle_id:=car_b launch_system:=false launch_map:=false \
  launch_localization:=false launch_perception:=false launch_planning:=false \
  launch_control:=false launch_system_monitor:=false"
```

保持 `launch_vehicle` 開啟：關閉它也會停止車輛的 `/tf_static`。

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

請選擇標頭指明 LiDAR 本身的點雲：經過前處理的 `/sensing/lidar/concatenated/pointcloud` 已經轉換到 `base_link`，對它做校正解的是另一條轉換鏈。影像要與相同串流、相同解析度的 CameraInfo 配對。

在 RViz 中檢查點雲會更新、影像可以辨識，而且你能依照軸向（而不只是名稱）指出 LiDAR 座標系與相機光學座標系。

## 步驟 2：校正板資料錄製

![相機看到的校正板，近距離](../figures/labs/lab1/board-near.webp)

*車上相機看到的近距離校正板。遠距離的位置在影像中佔的面積較小，但對旋轉的約束較好；一組好的資料兩者都有，並涵蓋整個共同視野。*

**擺放位置（Board Placement）** 是校正板一個獨特的位置與平面朝向。移動它，或繞垂直軸轉動它，就會形成新的擺放位置；為了更多幀而保持不動，或在它自己的平面內旋轉，則不會。

1. **規劃九個位置**，排成 3 × 3（近、中、遠三種距離各有左、中、右），全部都在兩個感測器共同的視野內。
2. **在每個位置**，先讓校正板正對相機，再嘗試繞垂直軸的 **另外兩個偏航角**。不同的偏航角就是不同的擺放位置，而你錄下的可用位置越多，之後的選擇就越多。
3. **保持不動**，每個朝向最多 10 秒。手不要碰到 ArUco 圖紙，也不要遮住 LiDAR 偵測器所需的板面；避免動態模糊、反光與遮擋。
4. **錄製一次背景暖機**：校正板位於 LiDAR 視野之外且場景靜止，至少 2 秒，*而且* 至少達到偵測器的暖機幀數（solid-600 預設組態為 20 幀，低於 10 Hz 時會超過 2 秒）。偵測器會從中學習空場景。

```bash
ros2 bag record -o ~/calib/bag01 \
  <lidar-cloud-topic> <image-topic> <camera-info-topic> /tf /tf_static
```

即使影像是壓縮的，也要錄製 CameraInfo。以 Ctrl-C 停止，讓 bag 正確收尾。不同 bag 之間不要改變感測器的安裝或相機的設定，也絕對不要混用不同車輛的 bag。

![相機看到的校正板，遠距離](../figures/labs/lab1/board-far.webp)

*同一塊校正板位於遠距離位置。*

## 步驟 3：錄製檔驗證

```bash
ros2 bag info ~/calib/bag01
```

檢查每個主題都有訊息，而不只是有名稱。然後 **停止即時的感測器啟動**（否則即時與錄製的訊息會混在相同的主題上），並重播到 RViz：每個位置與偏航角都應該出現，並帶有 CameraInfo 與 TF。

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

LCTK 會把影像主題的最後一段換成 `camera_info`，藉此推導出 CameraInfo 主題：`…/left/color/rect/image` 對應讀取 `…/left/color/rect/camera_info`，而這正是 ZED wrapper 所發佈的。請使用 **左側** 串流：步驟 7 中的 ZED 偏移是左相機的。如果你的錄製檔不符合這個規則，請橋接或重新對應它。對於壓縮的錄製檔，`image_topic` 是下一步中橋接的 **原始輸出**。感測器的 `qos` 保持不設定：預設的 BEST_EFFORT 訂閱可以接收任一種可靠性的發佈者。

```bash
just check ~/calib/session
```

`just check` 驗證的是工作階段設定，不是 bag：請自行把它的主題與 `ros2 bag info` 比對。

## 步驟 5：輔助校正

**偵測配對（Detection Pair）** 是相機與 LiDAR 對校正板的一組同步偵測；**擷取（Capture）** 則是 LCTK 所保留的偵測配對。當校正板靜止得夠久，而且是新的擺放位置時，輔助模式就會保留一筆擷取。使用三個終端機，依下列順序：

```bash
# 1：校正的 ROS 圖
just solver_mode=assisted enable_judge=false enable_overlay=true run ~/calib/session

# 2：僅限壓縮的錄製檔：解壓縮到工作階段的原始主題
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=<recorded-compressed-topic> -r out:=<session-image-topic>

# 3：bag，先播背景暖機
ros2 bag play ~/calib/bag01
```

只要 ROS 圖持續執行，擷取就會跨 bag 與重播累積；一次只播放一個 bag。**每次重新啟動 ROS 圖時，都要先重播暖機片段。**

開啟 <http://localhost:8080>。留意偵測、同步與靜止狀態的問題；檢視每筆擷取，並移除模糊、被遮擋或處於移動過渡中的擷取。LCTK 的 RViz 中的點雲疊圖會顯示投影到影像上的 LiDAR 點；隨著不同的擺放位置累積，校正板的邊緣應該會對得越來越準。

!!! warning "檢視頁面沒有身分驗證"
    它預設監聽 `127.0.0.1`。不要把它暴露在不受信任的網路上：任何連得到它的人都可以檢視擷取、載入封存檔並觸發匯出。

## 步驟 6：結果儲存

停止播放，等到擷取數不再改變，然後選擇 **Export archive…**。偵測封存檔（`out/detections.json`）包含保留下來的擷取，以及 `transform.rvec`／`transform.tvec` 中求得的轉換，單位為弧度與公尺，它把 LiDAR 座標對應到相機光學座標系。請把它與 bag 連同你所使用的 LCTK commit 一起保存。不要手動編輯封存檔，也不要手動反轉其中的轉換。

## 步驟 7：相機姿態匯出至 AutoSDV

每台車的感測器姿態都存放在它自己的檔案中：

```
src/param/autoware_individual_params/individual_params/config/<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml
```

LiDAR 的項目（`robin_w`、`vlp16`……）必須已經正確；相機的項目是 `zedxm_camera_link`。LCTK 的匯出工具會完成組合（LiDAR 姿態、封存檔的轉換、ZED 光學偏移），並且只更新該項目。先預覽：

```bash
ros2 run lctk_autoware_export export \
  --detections ~/calib/session/out/detections.json \
  --target ~/AutoSDV/src/param/autoware_individual_params/individual_params/config/car_b/autosdv_sensor_kit/sensor_kit_calibration.yaml \
  --camera-frame zedxm_camera_link \
  --lidar-frame robin_w \
  --dry-run
```

然後不加 `--dry-run` 再執行一次；第一次寫入時，它會保留 YAML 的 `.bak`。`individual_params` 是一個子模組：請先在其中提交並推送，再更新釘選的版本（[子模組同步順序](../guides/customizing/index.md#子模組推送順序)）。

??? note "自己計算組合"
    這個練習值得做一次。以封存檔中的 $T_{\text{opt}\leftarrow\text{lidar}}$（Rodrigues `rvec`、`tvec`）、YAML 中的 $T_{\text{base}\leftarrow\text{lidar}}$，以及 ZED 固定的 $T_{\text{link}\leftarrow\text{opt}}$：

    $$
    T_{\text{base}\leftarrow\text{link}} =
    T_{\text{base}\leftarrow\text{lidar}}\;
    T_{\text{opt}\leftarrow\text{lidar}}^{-1}\;
    T_{\text{link}\leftarrow\text{opt}}^{-1}
    $$

    對於 ZED X Mini 的左側串流，`zedxm_left_camera_frame_optical` 相對於 `zedxm_camera_link` 為 x −0.010、y 0.025、z 0.016 m，roll −π/2、pitch 0、yaw −π/2：也就是 ZED wrapper 的 `zed_macro.urdf.xacro` 中 camera link 到中心的偏移、左相機的偏移與光學旋轉。如果點雲的座標系不是 YAML 中的 LiDAR link，請從錄製的 TF 納入兩者之間的轉換。x、y、z 以公尺填寫，roll、pitch、yaw 以弧度填寫，並與匯出工具的預覽比較。

## 步驟 8：TF 驗證

重新建置，讓已安裝的 YAML 就是編輯過的那一份，然後依照步驟 1 啟動堆疊（在車上，或在你的電腦上關閉感測），並查詢 TF：

```bash
just build
ros2 run tf2_ros tf2_echo sensor_kit_base_link zedxm_camera_link
```

平移與旋轉應該與 YAML 相符（等價的朝向可能印出不同的歐拉角）。在 RViz 中把固定座標系設為 `sensor_kit_base_link`，加入帶有名稱與軸向的 TF 顯示項，並檢查相機的軸向指向相機所朝的方向。座標系有發佈，驗證的是設定，而不是準確度；後者是下一步的工作。

## 步驟 9：實驗：擺放位置的數量

由單一擺放位置得到的轉換並不會錯得很明顯；它是約束不足。請量測這個影響：

1. 從完整的資料（先存成 `detections_all.json`）開始，在檢視頁面中刪減到 **六個** 分布良好的擺放位置並匯出；接著移除擺放位置（連同各自的所有擷取），依序保留 **四個**、**兩個** 與 **一個**，每次都匯出。每個較小的集合都是前一個的子集；每次匯出前都要等估計值重新計算完成。如果你改變主意，**Load archive…** 可以還原完整的資料。
2. 用同一套裝置錄製一組 **獨立的保留資料**：使用不同的擺放位置，並且從不用於求解。
3. 對每個候選結果，用它的轉換把保留資料中校正板的角點從 LiDAR 座標投影到影像，並與相機偵測到的位置比較（見下文）。將誤差彙整為以像素計的 RMS，並 **給每個擺放位置相同的權重**，以免長時間靜止的位置主導結果。

對於 LiDAR 座標中的角點 $\mathbf{p}_l$、候選結果的旋轉 $R$ 與平移 $\mathbf{t}$、相機矩陣 $K$，以及偵測到的角點 $(u^{*}, v^{*})$：

$$
\mathbf{p}_c = R\,\mathbf{p}_l + \mathbf{t},\qquad
\begin{bmatrix}u\\v\\1\end{bmatrix} \propto K\,\mathbf{p}_c,\qquad
e = \left\lVert (u,v) - (u^{*},v^{*}) \right\rVert
$$

LCTK 在它的[外參驗證指南](https://github.com/NEWSLabNTU/LCTK/blob/main/book/src/user-guide/extrinsic-validation.md)中記載了這個評估程式的命令列規格；自己寫一個是很好的練習。請在查看誤差之前就選定並凍結每個候選結果。較低的重投影誤差只能在該組資料上比較候選結果；它不能證明某個校正是正確的。

其他值得以相同方式比較的因素（擺放位置的數量保持不變）：相同位置上偏航角的多樣性、只有近距離與遠近兼具的涵蓋範圍，以及只有中央與整個視野的涵蓋範圍。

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
