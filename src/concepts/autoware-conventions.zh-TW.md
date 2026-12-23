<!--
Translation Metadata:
- Source file: autoware-conventions.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# Autoware 管線與主題名稱

Autoware 是一條組件管線，而**它的主題名稱依循這條管線**，所以 `ros2 topic list`
讀起來就是一張系統的地圖。邊讀邊讓系統跑著；路徑規劃模擬就夠了：

```bash
just coss planning-sim     # 然後，在另一個已載入環境的終端機中：
ros2 topic list | sort     # 下面的管線，以名稱呈現
```

## 組件

![AutoSDV 所執行的 Autoware 管線](../figures/diagrams/pipeline.webp)

| 組件 | 消費 | 產出 | 在 AutoSDV 中 |
|---|---|---|---|
| **Sensing** | 原始感測器資料 | 清理、去畸變後的點雲；IMU；GNSS | 驅動程式加上前處理鏈 |
| **Localization** | 點雲、IMU、輪速里程計、地圖 | 車輛的姿態 | NDT、MCL 或視覺；參閱[定位方法](../guides/localization-methods.md) |
| **Perception** | 點雲、姿態、地圖，選配相機 | 偵測與追蹤到的物件 | CenterPoint，選配相機融合 |
| **Planning** | 姿態、物件、地圖 | 一條軌跡 | Autoware 的規劃堆疊 |
| **Control** | 軌跡、姿態、速度 | 轉向與加速命令 | MPC 橫向、PID 縱向 |
| **Vehicle interface** | 控制命令 | 致動器輸出；回報車輛狀態 | PCA9685 PWM、霍爾效應測速 |

**地圖餵給三個組件**：定位對它做匹配、感知用它過濾、規劃在它上面規劃路線；因此一個
地圖目錄裡有好幾種產物（[地圖](../guides/maps.md)）。**車輛介面閉合了迴路**：定位與
控制會消費它回報的狀態，所以速度回報錯誤時，症狀會出現在定位上。

## 主題命名空間

主題名稱的第一段就是擁有它的組件：

```
/sensing/lidar/concatenated/pointcloud
/localization/pose_estimator/pose_with_covariance
/perception/object_recognition/detection/objects
/planning/scenario_planning/trajectory
/control/command/control_cmd
/vehicle/status/velocity_status
```

所以主題名稱告訴你該看哪個組件，而 `ros2 topic list | grep ^/localization` 會顯示
定位的整個介面。

### 常見命名空間

除了各組件的前綴（`/sensing/` 再分為 `lidar/`、`imu/`、`gnss/`、`camera/`；
`/vehicle/status/` 是車輛回報的內容），`/map/` 存放已載入的地圖，`/system/` 是監控、
診斷與緊急處理，`/api/` 是對外介面（操作模式、路線規劃、engage）。Autoware 樹之外
則是 ROS 2 標準：

| 主題 | 意義 |
|---|---|
| `/tf`、`/tf_static` | 座標系轉換 |
| `/clock` | 模擬時間，當 `use_sim_time` 為 true 時 |
| `/diagnostics` | 節點健康狀態 |

### 完整主題名稱

| 片段 | 範例 | 意義 |
|---|---|---|
| 元件 | `localization` | 由哪個 Autoware 元件發佈 |
| 角色 | `pose_estimator` | 在該元件內負責的工作 |
| 內容 | `pose_with_covariance` | 承載的資料 |

中間那一段是*角色*而非實作：`pose_estimator` 是 `pose_source` 選定的那個估測器，
所以 NDT、CUDA NDT 與 MCL 都發佈到同一個主題，切換方法不需要改動下游任何東西。

## 座標系

| Frame | 意義 |
|---|---|
| `map` | 地圖所在的固定世界座標系 |
| `odom` | 連續但會漂移的座標系；平滑但非全域正確 |
| `base_link` | 車體，位於後軸中心 |
| 感測器座標系 | 例如 `velodyne`、`zed_camera_link`，相對 `base_link` 定位 |

這條鏈是 `map → odom → base_link → sensor`：定位提供 `map → odom`，輪速與 IMU
里程計提供 `odom → base_link`，感測器套件的校正提供其餘靜態的部分。感測器的安裝
位移存在於 TF 中；假設感測器*就是*車輛的組件會偏差那段位移，而 MCL 掃描正規化器
正是為了防止這一點。

## 訊息型別

`autoware_*` 型別是 Autoware 自己的；其餘是標準 ROS 型別：

| 型別 | 用於 |
|---|---|
| `sensor_msgs/PointCloud2` | LiDAR |
| `sensor_msgs/Imu`、`sensor_msgs/NavSatFix` | IMU、GNSS |
| `geometry_msgs/PoseWithCovarianceStamped` | 估計的姿態 |
| `autoware_perception_msgs/PredictedObjects` | 追蹤到的物件 |
| `autoware_planning_msgs/Trajectory` | 規劃出的路徑 |
| `autoware_control_msgs/Control` | 轉向與加速 |

!!! warning "`autoware_auto_*` 是舊的命名"

    Autoware 1.5.0 不定義較舊的 `autoware_auto_msgs` 型別，所以以它們錄製的 rosbag
    會毫無錯誤地播放，卻滿足不了任何訂閱者。這就是 Leo Drive 資料集需要遷移的原因；
    參閱[資料集與 Rosbag](../running/datasets.md)。

## 依命名空間除錯

沿著管線往前走，找出第一個輸出缺失或錯誤的組件：

```bash
ros2 topic hz /sensing/lidar/concatenated/pointcloud            # 感測還活著嗎？
ros2 topic hz /localization/pose_estimator/pose_with_covariance # 有姿態出來嗎？
ros2 topic echo /planning/scenario_planning/trajectory --once   # 有規劃嗎？
ros2 topic echo /control/command/control_cmd --once             # 有下命令嗎？
```

第一個沉默的就是故障所在；下游的一切都是症狀。「車輛不動」只有在規劃產出軌跡時，
才是控制問題。

## 下一步

- [執行時檢視](./inspecting.md)
- [定位方法](../guides/localization-methods.md)：什麼可以擔任 `pose_estimator`
  這個角色
- [詞彙表](./glossary.md)
