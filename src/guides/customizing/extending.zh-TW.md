<!--
Translation Metadata:
- Source file: extending.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 擴充感知與定位

你自己的偵測器、感測器、節點或姿態估測器要接在哪裡，以及各自必須發佈什麼。範例把你自己的 YOLO 模型放進 ZED X Mini 的偵測器，並把它的物件接到 Autoware 的追蹤器。

## 感知資料流

使用預設的 `perception_preset:=lidar_only` 時，兩個 LiDAR 偵測器的結果合併到 `/perception/object_recognition/detection/objects`，經過追蹤，再發佈到 `/perception/object_recognition/objects`。障礙物分割點雲（`/perception/obstacle_segmentation/pointcloud`）供應佔據網格（`/perception/occupancy_grid_map/map`）與緊急煞車。規劃只使用物件、點雲與網格。

![感知資料流：LiDAR 偵測結果經合併、追蹤與預測成為 object_recognition/objects，旁邊是障礙物點雲與佔據網格，三者都供應規劃與 AEB；你的偵測器在 multi_object_tracker 加入](../../figures/diagrams/extending-plugins.webp)

三個接入點：

| 接入點 | 你要做什麼 | 後果 |
|---|---|---|
| 感知**之前**：新的或不同的感測器 | 加入驅動程式，並把它的點雲或影像送進感測 | 主題與座標系符合感測的預期時，下游照常運作 |
| 感知**之中**：新的偵測器 | 發佈 `autoware_perception_msgs/msg/DetectedObjects`，並讓追蹤器使用它 | 追蹤器的輸入由 `components/tier4_perception_component.launch.xml` 中的 `object_recognition_tracking_multi_object_tracker_input_channels_param_path` 選定 |
| **取代**感知 | `launch_perception:=false launch_empty_objects_publisher:=false`，並由你的節點發佈 `/perception/object_recognition/objects` | 你也必須提供佔據網格與障礙物點雲，否則規劃與 AEB 會卡住 |

請以 `ros2 topic info -v <topic>` 檢查你的輸出是否有你預期的訂閱者；沒有訂閱者的主題是一條死路。

## 範例：以自訂模型進行 ZED 物件偵測

ZED SDK 能執行物件偵測器，回報已追蹤、深度來自立體視覺的 3-D 框。使用 `sensor_suite:=robin_zed` 時它**預設是開啟的**（感測器套件的 `sensing.launch.xml` 中的 `suite_enable_zed_od`），但它的輸出沒有到達任何地方：

| 來源 | 發佈 | 讀取者 |
|---|---|---|
| ZED SDK 偵測器，在 ZED 節點內 | `/sensing/camera/zedxm/obj_det/objects`（`zed_msgs/ObjectsStamped`） | `autoware_zed_converter` |
| `autoware_zed_converter` | `/perception/object_recognition/detection/camera_objects`（`DetectedObjects`） | **沒有**：Autoware 1.5.0 中沒有節點訂閱它 |
| 光達：CenterPoint + 分群 | `/perception/object_recognition/detection/objects` | `multi_object_tracker`，接著 prediction，再到 `/perception/object_recognition/objects`，由規劃讀取 |

如果你不用它，請以 `enable_zed_object_detection:=false` 釋出 GPU。

### 步驟 1：自訂 YOLO 模型

SDK 會自行執行類似 YOLO 的 ONNX 模型（`CUSTOM_YOLOLIKE_BOX_OBJECTS`）。以固定的輸入尺寸匯出 Ultralytics 模型：

```bash
yolo export model=best.pt format=onnx simplify=True dynamic=False imgsz=512
```

把 `.onnx` 複製到車上，並在 ZED 節點的最後一個參數檔 [`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/config/zed_object_detection.yaml`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/blob/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch/config/zed_object_detection.yaml) 中設定它，因此不需要修改驅動程式：

```yaml
    object_detection:
      detection_model: 'CUSTOM_YOLOLIKE_BOX_OBJECTS'    # 取代 MULTI_CLASS_BOX_ACCURATE
      custom_onnx_file: '/home/<user>/models/best.onnx' # 絕對路徑；留空會讓節點停止
      custom_onnx_input_size: 512                       # 你匯出時使用的 imgsz
      custom_class_count: 2                             # 你的模型的類別數
      class_000: {label: 'person', model_class_id: 0, enabled: true, confidence_threshold: 50.0}
      class_001: {label: 'car',    model_class_id: 1, enabled: true, confidence_threshold: 50.0}
```

只會讀取 `class_000` 到 `class_<count-1>`；其他逐類別的鍵在 ZED wrapper 的 `custom_object_detection.yaml` 中。第一次在車上啟動、以及每次權重改變時，會花數分鐘建置 TensorRT 引擎，期間不會發佈任何物件。檢查：

```bash
ros2 topic echo /sensing/camera/zedxm/obj_det/objects --field objects
```

### 步驟 2：偵測結果轉換器

`/sensing/zed_object_converter` 把 ZED 物件轉換成 Autoware 的 `DetectedObjects`：

| ZED 欄位 | Autoware 欄位 | 規則 |
|---|---|---|
| `label`、`sublabel` | `classification` | 先看 `label_map`；接著是 Autoware 類別名稱與 ZED 的寫法，不分大小寫（`person` → PEDESTRIAN、`car`、`truck`、`bus`、`bicycle`、`motorbike`、`animal`、…）；內建的 `Vehicle` 依 sublabel；其他為 UNKNOWN |
| `dimensions_3d`（寬、高、長） | `shape.dimensions`（x = 長、y = 寬、z = 高） | 重新排列；形狀是方框 |
| `position` | 姿態的位置 | 非有限值的位置會被丟棄，並發出限頻的警告 |
| `confidence`（0-100） | `existence_probability`（0-1） | 低於 0.4 會被丟棄 |

其他類別名稱以 `label_map` 的 `"zed_name:AUTOWARE_NAME"` 條目對映。目前還沒有啟動檔會轉送它，所以請以 `use_autoware_converter:=false` 關閉堆疊的轉換器，並在堆疊旁執行你自己的：

```bash
ros2 run autoware_zed_converter autoware_zed_converter_node --ros-args \
  -r __node:=zed_object_converter -r __ns:=/sensing \
  -p input_topic:=/sensing/camera/zedxm/obj_det/objects \
  -p output_topic:=/perception/object_recognition/detection/camera_objects \
  -p existence_probability_threshold:=0.4 \
  -p 'label_map:=["cone:UNKNOWN", "rc_car:CAR"]'
```

### 步驟 3：追蹤器整合

`multi_object_tracker` 最多接受十二個輸入通道；`lidar_only` 只用一個，即合併後的 LiDAR 物件。Autoware 的啟動檔從不設定第 08 到 12 個插槽，所以相機可以從命令列使用第 08 個插槽：

```bash
just launch "vehicle_id:=my_car \
  input/detection08/objects:=/perception/object_recognition/detection/camera_objects \
  input/detection08/channel:=camera_vru"
```

通道名稱必須存在於 [`src/launcher/autosdv_launch/config/perception/object_recognition/tracking/multi_object_tracker/input_channels.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/perception/object_recognition/tracking/multi_object_tracker/input_channels.param.yaml)。`camera_vru` 可以開始新的追蹤，並信任類別與存在機率，不信任尺寸或方向。若要用你自己的通道，請在該檔案中加入一個條目（[參數檔編輯](settings.md#參數檔編輯)）。

拼錯的參數會被默默忽略，所以請以相同的參數做一次 `play_launch dump`，檢查追蹤器的條目：

```bash
node=/perception/object_recognition/tracking/multi_object_tracker
sed -n "\#^    $node:#,\#^    /#p" tmp/dump.yaml | grep input/detection08
```

!!! warning "這種接法的風險"
    - 一個人可能產生兩條追蹤（一個 `UNKNOWN` 分群與一個 `PEDESTRIAN` 相機物件），而追蹤器不會把它們合併。請在 RViz 中檢查。
    - 這種接法只以 `play_launch dump` 檢查過，從未在車上行駛。信任它之前，先在偵測器開啟時錄一份 bag，並在你的路線上與單純的 `lidar_only` 比較。

### 自訂偵測器

你自己的偵測器使用同一個插槽，發佈 `autoware_perception_msgs/msg/DetectedObjects`，並包含：

- `header.stamp` 為擷取時間，以及一個有 TF 通往 `map` 的 `header.frame_id`；
- 每個物件都有 `existence_probability`，以及至少一個 `classification`；
- 帶有正規化四元數的位置，以及 `shape.type` 為 `BOUNDING_BOX`，其中 x = 長、y = 寬、z = 高，全都為正。

2-D 影像偵測器的 3-D 位置可由 ZED 的深度點雲（`/sensing/camera/zedxm/point_cloud/cloud_registered`）取得，或投影到地面。沒有看到任何東西時，請發佈空陣列。

**代價。**偵測器與 LiDAR 感知及 CUDA NDT 共用 Orin 的 GPU；請以 `scripts/profiling/jetson_gpu_sampler.py -o tmp/gpu_on.csv` 量測，偵測器開啟與關閉各一次。

## 堆疊旁的自訂節點

`autosdv.launch.yaml` 沒有供額外節點使用的掛點；等堆疊啟動後，在同一份複製中從第二個終端機啟動你的節點：

```bash
ros2 run my_pkg my_node
ros2 launch my_pkg my_node.launch.xml
```

依 bag 的時鐘執行時（`just map replay`、`just coss logging-sim`），請使用 `use_sim_time:=true`。若要隨堆疊啟動，請在你的 fork 中從 `autosdv.launch.yaml` 引入你的啟動檔。

## 替換姿態估測器

提供 `launch/pose_estimator.launch.xml` 的套件可以取代 NDT，CUDA 匹配器就是如此；請從 [`src/localization/cuda_ndt_matcher/src/cuda_ndt_matcher_launch/launch/pose_estimator.launch.xml`](https://github.com/NEWSLabNTU/cuda_ndt_matcher/blob/6cd9cca6927c58c5c86f8879f775779c830fbff0/src/cuda_ndt_matcher_launch/launch/pose_estimator.launch.xml) 複製它的介面，其中宣告了你的啟動檔會收到的參數（`input_pointcloud`、`input_initial_pose_topic`、`output_pose_with_covariance_topic`、…）。你的估測器必須在它得到的 `output_pose_with_covariance_topic` 上發佈 `geometry_msgs/msg/PoseWithCovarianceStamped`；EKF 會融合它。以下列方式選用：

```bash
pose_source:=ndt pose_source_package:=my_pose_estimator
```

`pose_source:=ndt` 是必要的，因為這個外掛取代的是 NDT 的位置。參閱[定位方法](../localization-methods.md)。

## TensorRT 引擎

你自己的新 ONNX 模型會在第一次啟動時，針對確切的 GPU 與 TensorRT 版本編譯成引擎，寫在 `.onnx` 檔的旁邊；所以請在車上、在可寫入的模型目錄中建置（`just setup-autoware-data`）。參閱 [TensorRT 引擎](../../getting-started/installation/recommended.md#tensorrt-引擎)。
