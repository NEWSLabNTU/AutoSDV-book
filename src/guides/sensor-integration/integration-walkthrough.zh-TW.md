<!--
Translation Metadata:
- Source file: integration-walkthrough.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 整合範例：Robin-W LiDAR

本頁跟著 **Seyond Robin-W LiDAR** 走過讓它成為 AutoSDV 一部分的每一個檔案。其他每種感測器都使用相同的位置；若要加入你自己的感測器，請接著閱讀[新增感測器](./adding-sensor.md)。

在以下路徑中，`<kit>` 是 [`src/sensor_kit/autosdv_sensor_kit_launch`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764)，`<car>` 是 `src/param/autoware_individual_params/individual_params/config/<vehicle_id>`。

| 項目 | 位置 |
|---|---|
| 驅動程式 | [`src/sensor_component/external/seyond_ros_driver/`](https://github.com/NEWSLabNTU/seyond_ros_driver/tree/80d56c3a0be0635c322b4f94928447969ca706ed) |
| 安裝位置，各車不同 | `<car>/autosdv_sensor_kit/sensor_kit_calibration.yaml` |
| 座標系 | `<kit>/autosdv_sensor_kit_description/urdf/sensor_kit.xacro` |
| 驅動程式啟動 | `<kit>/autosdv_sensor_kit_launch/launch/lidar.launch.xml` |
| 原始主題到 Autoware | `<kit>/autosdv_sensor_kit_launch/launch/pointcloud_preprocessor.launch.py` |

## 實體感測器

Robin-W 是一顆面向前方的固態 LiDAR，水平視野為 120°。它從 `172.168.1.10` 透過乙太網路送出資料。網路設定與各項設定在 [LiDAR 感測器](./lidar.md)中。

## 驅動程式套件

驅動程式是一個 Git 子模組。它連線到感測器，並以 `PointXYZIRCAEDT` 配置發佈 `sensor_msgs/PointCloud2`，其中帶有每個點的時間偏移量。有了這個偏移量，CUDA 管線才能修正掃描期間的車輛運動。

## 安裝位置

每台車都有自己的檔案。car B 檔案中的 Robin-W 項目：

```yaml
sensor_kit_base_link:
  robin_w:
    x: 0.0
    y: 0.0
    z: 0.0
    roll: 3.14159
    pitch: -1.5708
    yaw: 0.0
```

位置仍然是零，因為還沒有在那台車上量測過。

### 安裝旋轉

之所以有這個旋轉，是因為 Robin-W 的軸向與 ROS 使用的不同：

| 軸 | Robin-W | ROS (REP-103) |
|---|---|---|
| X | 上 | 前 |
| Y | 右 | 左 |
| Z | 前 | 上 |

180° 的 roll 與 -90° 的 pitch 會把一組軸向轉成另一組。沒有它們，點雲在 RViz 中會直立起來。

## 座標系

`sensor_kit.xacro` 由這六個數字建立座標系 `robin_w`：

```xml
<joint name="robin_w_joint" type="fixed">
  <origin
    xyz="${calibration['sensor_kit_base_link']['robin_w']['x']} ..."
    rpy="${calibration['sensor_kit_base_link']['robin_w']['roll']} ..."
  />
  <parent link="sensor_kit_base_link"/>
  <child link="robin_w"/>
</joint>
```

## 驅動程式啟動

`lidar.launch.xml` 會啟動所選 `lidar_model` 的驅動程式：

```xml
<push-ros-namespace namespace="lidar"/>
...
<group if="$(eval &quot;'$(var lidar_model)'=='robin-w'&quot;)">
  <include file="$(find-pkg-share autosdv_sensor_kit_launch)/launch/seyond_robin_w.launch.xml"
           if="$(var launch_driver)">
    <arg name="device_ip" value="$(var robin_w_device_ip)"/>
    <arg name="frame_id" value="robin_w"/>
  </include>
</group>
```

- `frame_id` 指名上面建立的座標系。兩者必須一致。
- 驅動程式發佈 `iv_points`。命名空間使它成為 `/sensing/lidar/iv_points`。
- `lidar_model` 來自該車的 `sensor_suite`，例如 `robin_zed`。

## 前處理

Autoware 不讀取原始主題。`pointcloud_preprocessor.launch.py` 依型號查出它，並且不論使用哪一顆 LiDAR，都發佈一份位於 `base_link` 的點雲：

```python
LIDAR_TOPICS = {
    "vlp32c": "/sensing/lidar/velodyne_points",
    "vlp16": "/sensing/lidar/velodyne_points",
    "cube1": "/sensing/lidar/bf_lidar/points_raw",
    "robin-w": "/sensing/lidar/iv_points",
}
```

因此，Robin-W 的資料會走這條路徑：

1. 感測器透過乙太網路送出封包。
2. 驅動程式發佈 `/sensing/lidar/iv_points`，位於座標系 `robin_w`。
3. 前處理器把它轉換到 `base_link`，並發佈 `/sensing/lidar/concatenated/pointcloud`。
4. 定位與感知讀取該主題。

## 驗證

在堆疊執行時：

```bash
ros2 topic hz /sensing/lidar/iv_points
ros2 topic hz /sensing/lidar/concatenated/pointcloud
ros2 run tf2_ros tf2_echo sensor_kit_base_link robin_w
```
