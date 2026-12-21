<!--
Translation Metadata:
- Source file: 07-ros2-instrumenting-a-drive.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 7. ROS 2 節點、主題與啟動檔

撰寫一個小型的 ROS 2 套件，用來觀察一段錄製好的 AutoSDV 行駛：它訂閱車輛的狀態、算出車子走了多遠、開得多快，把這些數字發佈出去，並回應重設請求。過程中你會在真實的車輛主題上用到構成 AutoSDV 其餘一切的五種機制（**發佈／訂閱、參數、服務、啟動檔，以及錄製與重播**），而不必動到 Autoware 本身。

| | |
|---|---|
| **你將會** | 檢視一份錄製檔；撰寫一個帶有參數、計時器與服務的 Python 節點、第二個負責顯示的節點，以及一個啟動檔；錄製並重播你的節點輸出；診斷一個什麼都收不到的訂閱者 |
| **你需要** | 任何一台 AutoSDV 機器（不需要車）：[推薦安裝方式](../getting-started/installation/recommended.md)或[容器](../running/container.md) |
| **時間** | 大約一天，分散在一週內 |
| **先備內容** | [路徑規劃模擬](../tutorial/02-planning-simulation.md)、[執行時檢視](../concepts/inspecting.md)、[啟動檔](../concepts/launch-files.md) |

## 系統總覽

![播放中的 drive_bag 將 /localization/kinematic_state 與 /vehicle/status/velocity_status 送入 vehicle_monitor，後者向 dashboard 節點發佈 /lab0/distance、/lab0/max_speed 與 /lab0/seconds_over，並回應 ros2 service call 對 ~/reset 的呼叫](../figures/diagrams/ros2-monitor.webp)

| 節點 | 訂閱 | 發佈 |
|---|---|---|
| `vehicle_monitor` | `/localization/kinematic_state`（`nav_msgs/msg/Odometry`）、`/vehicle/status/velocity_status`（`autoware_vehicle_msgs/msg/VelocityReport`） | `/lab0/distance`、`/lab0/max_speed`、`/lab0/seconds_over`（皆為 `std_msgs/msg/Float32`） |
| `dashboard` | 三個 `/lab0/...` 主題 | 終端機 |

| 參數（屬於 `vehicle_monitor`） | 型別 | 預設 | 意義 |
|---|---|---|---|
| `speed_threshold` | double | 3.0 | 速度門檻，單位 m/s，高於此值的時間會計入 `seconds_over` |
| `publish_rate_hz` | double | 2.0 | 三項統計值的發佈頻率 |
| `window_seconds` | double | 30.0 | 節點在紀錄中輸出任何滾動數值時所涵蓋的近期時間長度，**不** 用於發佈的統計值 |

`vehicle_monitor` 另外提供 `~/reset`（`std_srvs/srv/Trigger`）：它將三項統計值歸零，並回覆 `success: true` 與一則說明清除了哪些項目的訊息。

**這三項統計值都是累計的**，從節點啟動或上次重設開始計算：總距離、最高速度、高於門檻的總時間。只限於最近 30 秒的距離，並不是車輛行駛的距離。

## 步驟 0：行駛錄製

錄製檔會代替車輛：重播它會把主題放回 ROS 圖上，而訂閱的節點無法分辨那是錄製檔還是車輛。請從路徑規劃模擬器製作一份：依照[路徑規劃模擬](../tutorial/02-planning-simulation.md)啟動它，設定姿態與目標，並在車輛行駛時執行：

```bash
ros2 bag record -o ~/lab0/drive_bag \
    /localization/kinematic_state /vehicle/status/velocity_status
```

行駛幾分鐘，其間經歷幾次速度變化，然後以 Ctrl-C 停止錄製並關閉模擬器。請保留這個 bag：以下每個數字都是從它讀出來的，而你可以從模擬器自己的路線得知它真正的距離與最高速度。

## 步驟 1：Bag 檢視

```bash
cd ~/lab0
ros2 bag info drive_bag          # 時長、主題、訊息數；不發佈任何東西
ros2 bag play drive_bag          # 以錄製時的頻率把訊息放回 ROS 圖上
```

播放期間，在第二個終端機中逐一執行下列指令：

```bash
ros2 topic list
ros2 topic info -v /localization/kinematic_state
ros2 topic echo /localization/kinematic_state --once
ros2 topic hz /vehicle/status/velocity_status
ros2 interface show autoware_vehicle_msgs/msg/VelocityReport
```

在撰寫任何程式碼之前，先記下三件事：

1. 每個主題的訊息型別，以及 `nav_msgs/msg/Odometry` 中存放位置的欄位（`pose.pose.position`，位於 map 座標系）；
2. `ros2 topic hz` 回報的頻率，並與 `ros2 bag info` 的訊息數除以時長相比較；兩者必須一致；
3. `ros2 topic info -v` 回報的內容：發佈者、訂閱者，以及發佈者所提供的 **可靠性（reliability）**。步驟 7 會拿它和一個無法運作的發佈者比較。

如果 `ros2 topic hz` 什麼都沒印出，表示重播已經結束，或兩個終端機使用了不同的 `ROS_DOMAIN_ID` 或中介軟體。

## 步驟 2：套件設定

```bash
mkdir -p ~/lab0/src && cd ~/lab0/src
ros2 pkg create --build-type ament_python --license Apache-2.0 lab0_monitor \
  --dependencies rclpy nav_msgs autoware_vehicle_msgs std_msgs std_srvs
cd lab0_monitor && mkdir -p launch config
```

```
lab0_monitor/
├── package.xml
├── setup.py                 ← entry_points and data_files to edit
├── lab0_monitor/            the Python module: the nodes are files in it
│   ├── vehicle_monitor.py   ← to write
│   ├── dashboard.py         ← to write
│   └── sensor_echo.py       ← Step 7
├── launch/lab0.launch.xml   ← to write
└── config/params.yaml       ← to write
```

這個目錄結構有兩點造成了第一週的大多數錯誤：`lab0_monitor/lab0_monitor/` 是 **模組**，而其中的檔案在 `setup.py` 的 `entry_points` 底下宣告之前，**無法** 用 `ros2 run` 執行。launch 與 config 目錄也要安裝：在 `setup.py` 開頭加入 `import os` 與 `from glob import glob`，並在 `data_files` 加入：

```python
(os.path.join('share', package_name, 'launch'), glob('launch/*.xml')),
(os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
```

```bash
cd ~/lab0
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep lab0_monitor
```

!!! tip "`source install/setup.bash` 只對單一終端機有效"
    在每個終端機都要重做一次，任何新增檔案的建置之後也要。出現 `Package 'lab0_monitor' not found` 幾乎總是因為這件事。使用 `--symlink-install` 時，修改既有的 `.py` 檔案不必重新建置就會生效；新檔案仍然需要建置一次。

## 步驟 3：`vehicle_monitor` 節點

![節點的組成](../figures/labs/lab0/ros2-node.webp)

*節點的組成：參數由操作者設定，訂閱的訊息由 ROS 圖送達，計時器自行觸發，而 `rclpy.spin()` 負責呼叫它們全部；回呼函式從來不是由節點自己呼叫的。*

可以從這個骨架開始：

```python
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from autoware_vehicle_msgs.msg import VelocityReport
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class VehicleMonitor(Node):
    def __init__(self):
        super().__init__('vehicle_monitor')
        self.threshold = self.declare_parameter('speed_threshold', 3.0).value
        self.distance = 0.0
        self.declare_parameter('window_seconds', 30.0)
        rate = self.declare_parameter('publish_rate_hz', 2.0).value

        self.pub_distance = self.create_publisher(Float32, '/lab0/distance', 10)
        # ... 另外兩個發佈者
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_odom, 10)
        # ... VelocityReport 的訂閱
        self.create_timer(1.0 / rate, self.publish)
        # 步驟 4：self.create_service(Trigger, '~/reset', self.on_reset)

    def on_odom(self, msg: Odometry):
        ...   # 加上與前一個位置之間的位移

    def publish(self):
        self.pub_distance.publish(Float32(data=float(self.distance)))
        # ...


def main():
    rclpy.init()
    rclpy.spin(VehicleMonitor())
```

- **距離** 是對連續的 `pose.pose.position` 加總 $\sqrt{\Delta x^2 + \Delta y^2}$：也就是行駛路徑的長度，而不是從起點算起的直線距離。
- **速度** 是 `VelocityReport` 的 `longitudinal_velocity`。
- **`seconds_over`** 是連續的 `VelocityReport` 其 **`header.stamp`** 之間間隔的總和：當結束該間隔的那筆回報高於門檻時，就加上這段間隔；第一筆回報不加任何東西。

!!! warning "使用 `header.stamp`，絕對不要用系統時鐘"
    不論重播倍率為何，時間戳描述的都是那段行駛；`time.time()` 描述的則是重播。使用系統時鐘的監控節點在實時播放時是對的，在 `ros2 bag play -r 5` 時則會小五倍。另一個常見錯誤是計算訊息數，而不是累加間隔。

在 `setup.py` 中註冊它。左邊的名稱就是 `ros2 run` 所使用的名稱：

```python
entry_points={
    'console_scripts': [
        'vehicle_monitor = lab0_monitor.vehicle_monitor:main',
    ],
},
```

建置、啟動監控節點，然後在另一個終端機把 bag 播放 **一次** 並觀察：

```bash
ros2 run lab0_monitor vehicle_monitor --ros-args -p speed_threshold:=2.4
ros2 bag play ~/lab0/drive_bag            # 終端機 2
ros2 topic echo /lab0/distance            # 終端機 3
```

bag 播放時距離會增加，播完就停止。每個數字都要在恰好完整播放一次之後讀取：統計值是累計的，所以播放兩次會回報兩倍的距離。接著試試 `ros2 bag play drive_bag -r 5`：三個數字都不應改變。

## 步驟 4：重設服務

加入 `~/reset`（`std_srvs/srv/Trigger`）：將統計值歸零，回覆 `success=True` 與一則說明清除了哪些項目的訊息。

```bash
ros2 service list | grep reset
ros2 service call /vehicle_monitor/reset std_srvs/srv/Trigger
```

重點是距離真的會歸零，這樣不必重新啟動節點就能讀取第二次播放的結果。**為什麼用服務而不是主題？** 主題是沒有回應的廣播；服務則把請求與回覆配成一對，當呼叫者需要知道事情已經完成時，你要的正是這個。

## 步驟 5：儀表板、啟動檔與參數

`dashboard.py` 訂閱三個 `/lab0/...` 主題，並以計時器重新繪製一張表。它不做任何計算；每個數字都是透過主題送來的。它從 **自己的** `speed_threshold` 參數顯示目前使用的門檻：節點只會讀取它自己宣告的參數。請在 `setup.py` 中把它註冊在監測節點旁邊：`'dashboard = lab0_monitor.dashboard:main',`。例如，在某份錄製檔播放一次結束時：

```
  AutoSDV monitor           threshold 2.4 m/s
  --------------------------------------------
  distance           229.9 m
  max speed            4.0 m/s
  seconds over        40.9 s
```

`config/params.yaml`：

```yaml
vehicle_monitor:
  ros__parameters:
    speed_threshold: 2.4
    window_seconds: 90.0
    publish_rate_hz: 2.0
```

`launch/lab0.launch.xml` 會啟動兩個節點並載入該檔案：

```xml
<launch>
  <arg name="speed_threshold" default="2.4"/>
  <node pkg="lab0_monitor" exec="vehicle_monitor" name="vehicle_monitor">
    <param from="$(find-pkg-share lab0_monitor)/config/params.yaml"/>
    <param name="speed_threshold" type="float" value="$(var speed_threshold)"/>
  </node>
  <node pkg="lab0_monitor" exec="dashboard" name="dashboard" output="screen">
    <param name="speed_threshold" type="float" value="$(var speed_threshold)"/>
  </node>
</launch>
```

```bash
ros2 launch lab0_monitor lab0.launch.xml
ros2 launch lab0_monitor lab0.launch.xml speed_threshold:=8.0
```

儀表板應該先回報 2.4，再回報 8.0。

!!! warning "四個啟動檔陷阱，其中三個很難看懂"
    - ROS 2 的 *double* 在 XML 中是 `type="float"`；`type="double"` 會引發 `ValueError: Got invalid type identifier 'double'`。
    - XML 註解不可包含兩個連續的連字號：把 `--flag` 註解掉會使整個檔案無法解析（`not well-formed (invalid token)`）。
    - `<param from="…"/>` 必須放在覆寫項 **之前**：寫在後面的話，檔案會無聲地蓋掉命令列的值。
    - 沒有 `output="screen"` 時，儀表板會正確執行，卻什麼都不顯示：除非另外指定，啟動檔會把節點的標準輸出送到它的紀錄檔。

## 步驟 6：錄製與重播

在那段行駛流經你的節點時，錄製你的節點所發佈的內容（而不是車輛的）。使用三個終端機：

```bash
ros2 launch lab0_monitor lab0.launch.xml                                     # 1
ros2 bag record -o ~/lab0/monitor_bag /lab0/distance /lab0/max_speed /lab0/seconds_over   # 2，在 3 之前
ros2 bag play ~/lab0/drive_bag -r 5                                          # 3
```

重播結束後停止錄製；`ros2 bag info monitor_bag` 應該顯示三個主題，且訊息數相同。接著停止 launch，把新的 bag 重播給單獨執行的儀表板：

```bash
ros2 run lab0_monitor dashboard
ros2 bag play ~/lab0/monitor_bag
```

數字會和先前完全一樣地填入，而此時沒有監控節點在執行，也沒有任何車輛。對訂閱者來說，重播的錄製檔與即時的發佈者是同一回事，這就是為什麼你可以先在桌前對著 bag 開發，之後再到車上驗證。

## 步驟 7：QoS 不相符的診斷

兩支小程式。第一支是以 20 Hz 發佈速度的感測器替身：

```python
# speed_sensor.py：以 python3 speed_sensor.py 執行
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32

rclpy.init()
node = Node('speed_sensor')
pub = node.create_publisher(Float32, '/sensing/speed_raw', qos_profile_sensor_data)
node.create_timer(0.05, lambda: pub.publish(Float32(data=1.5)))
rclpy.spin(node)
```

第二支是應該把它印出來的節點。將它以 `sensor_echo.py` 加入套件、註冊，然後重新建置：

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class SensorEcho(Node):
    def __init__(self):
        super().__init__('sensor_echo')
        self.count = 0
        self.create_subscription(Float32, '/sensing/speed_raw', self.on_speed, 10)
        self.create_timer(1.0, self.report)

    def on_speed(self, msg):
        self.count += 1

    def report(self):
        self.get_logger().info(f'received {self.count} messages in the last second')
        self.count = 0


def main():
    rclpy.init()
    rclpy.spin(SensorEcho())
```

兩個都執行。echo 節點每秒都回報零，而第三個終端機卻有不同的說法：

```bash
ros2 topic hz /sensing/speed_raw          # 約 20 Hz：流量是真的
ros2 topic info -v /sensing/speed_raw     # 比較兩個端點的 QoS
```

兩個檔案單獨來看都沒有錯；問題出在訂閱如何與發佈者 *配對*。請從 `ros2 topic info -v` 找出原因，就地修正 `sensor_echo.py`，並寫下：每道指令回報了什麼、用一兩句話說明原因、確切的修改內容，以及並列的兩份 QoS 設定。

??? note "答案：請自己找到之後再打開"
    ![QoS 不相符](../figures/labs/lab0/ros2-qos.webp)

    替身以 `BEST_EFFORT` 發佈。預設的訂閱（`depth 10`）要求的是 `RELIABLE`。要求可靠的讀取端不會接受盡力而為的寫入端，所以 DDS 從未把它們連在一起：訂閱建立了，回呼函式從不觸發，`ros2 topic hz` 持續回報流量，而且沒有任何東西記錄錯誤，因為並沒有東西失敗；唯一的例外是 rclpy 的一行警告，它會指出不相容的政策 `RELIABILITY`。修正方式是改一個引數：在 `create_subscription` 中使用 `qos_profile_sensor_data`（或帶有 `reliability=BEST_EFFORT` 的 `QoSProfile`）。這條規則是單向的：盡力而為的訂閱者與兩種發佈者都能配對，所以要求盡力而為只會增加配對的機會。感測器驅動程式是刻意以盡力而為發佈的，因此當你的訂閱者收不到感測器的任何資料時，這是第一個要檢查的地方。

## 疑難排解

| 症狀 | 原因或處理方式 |
|---|---|
| `Package 'lab0_monitor' not found` | 這個終端機在建置之後沒有重新 source，或建置失敗 |
| `ros2 run` 找不到執行檔 | 節點不在 `setup.py` 的 `entry_points` 底下，或新增檔案後沒有重新建置 |
| 每項統計值都停在零 | 訂閱從未觸發：檢查主題名稱，再對兩端執行 `ros2 topic info -v` |
| 距離大了許多倍 | 同時有兩個重播，或節點在兩次播放之間一直執行 |
| `-r 5` 時 `seconds_over` 小五倍 | 用了系統時鐘而不是 `header.stamp` |
| 距離太小，而且三項都差了相同的比例 | 統計值採用時間視窗，而不是累計 |
| 名為 `lab0/distance` 的主題出現在節點的命名空間底下 | 少了開頭的斜線 |
| 在 `ros2 launch` 下儀表板什麼都沒印出 | 缺少 `output="screen"` |
| `ValueError: Got invalid type identifier 'double'` | 在 XML 中，double 要寫成 `type="float"` |
| `speed_threshold:=8.0` 沒有效果 | `<param from=…>` 寫在覆寫項之後 |
| 第二個終端機看不到任何主題 | `ROS_DOMAIN_ID` 或中介軟體不同；在 AutoSDV 中，進入儲存庫目錄，讓 direnv 設定好兩者 |

## 成果

一個可運作的套件，能把車輛主題轉換成衍生數值，並具備參數、一個服務、一個啟動檔與一份自身輸出的錄製檔；以及一個習慣：資料沒有送達時，先檢查 `ros2 topic info -v` 再去讀程式碼。之後每一章所駕駛的，都是由同樣這些元件以更大的規模構成的。
