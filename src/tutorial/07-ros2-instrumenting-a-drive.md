# 7. ROS 2 Nodes, Topics and Launch

Write a small ROS 2 package that watches a recorded AutoSDV drive: it subscribes to the
car's state, works out how far and how fast it went, publishes those numbers, and
answers a reset request. Along the way you use the five mechanisms the rest of AutoSDV
is built from: **publish/subscribe, parameters, services, launch files, and recording
and replay**.

| | |
|---|---|
| **You need** | any AutoSDV machine (no car): [Recommended Installation](../getting-started/installation/recommended.md) or the [container](../running/container.md) |
| **Time** | about a day, spread over a week |
| **Builds on** | [Planning Simulation](../tutorial/02-planning-simulation.md), [Runtime Inspection](../concepts/inspecting.md), [Launch Files](../concepts/launch-files.md) |

## System Overview

![A played drive_bag feeds /localization/kinematic_state and /vehicle/status/velocity_status to vehicle_monitor, which publishes /drive_monitor/distance, /drive_monitor/max_speed and /drive_monitor/seconds_over to the dashboard node and answers ~/reset from ros2 service call](../figures/diagrams/ros2-monitor.webp)

| node | subscribes | publishes |
|---|---|---|
| `vehicle_monitor` | `/localization/kinematic_state` (`nav_msgs/msg/Odometry`), `/vehicle/status/velocity_status` (`autoware_vehicle_msgs/msg/VelocityReport`) | `/drive_monitor/distance`, `/drive_monitor/max_speed`, `/drive_monitor/seconds_over` (all `std_msgs/msg/Float32`) |
| `dashboard` | the three `/drive_monitor/...` topics | the terminal |

| parameter (of `vehicle_monitor`) | type | default | meaning |
|---|---|---|---|
| `speed_threshold` | double | 3.0 | speed in m/s above which time counts toward `seconds_over` |
| `publish_rate_hz` | double | 2.0 | how often the three statistics are published |
| `window_seconds` | double | 30.0 | the span of any rolling figure the node logs, **not** of the published statistics |

`vehicle_monitor` also offers `~/reset` (`std_srvs/srv/Trigger`), which zeroes the
statistics. **The three statistics are cumulative** since the node started or was last
reset: total distance, greatest speed, total time above the threshold.

## Step 0: Drive Recording

A recording stands in for the car: a subscriber cannot tell a replay from the vehicle.
Start the planning simulator as in [Planning Simulation](../tutorial/02-planning-simulation.md),
set a pose and a goal, and while the car drives:

```bash
ros2 bag record -o ~/drive_monitor_ws/drive_bag \
    /localization/kinematic_state /vehicle/status/velocity_status
```

Drive for a couple of minutes through a few speed changes, then Ctrl-C the recorder and
stop the simulator. Keep this bag; every figure below is read from it.

## Step 1: Bag Inspection

```bash
cd ~/drive_monitor_ws
ros2 bag info drive_bag          # duration, topics, message counts; publishes nothing
ros2 bag play drive_bag          # puts the messages back on the graph at the recorded rate
```

While it plays, in a second terminal:

```bash
ros2 topic list
ros2 topic info -v /localization/kinematic_state
ros2 topic echo /localization/kinematic_state --once
ros2 topic hz /vehicle/status/velocity_status
ros2 interface show autoware_vehicle_msgs/msg/VelocityReport
```

Before writing code, note:

1. each topic's message type, and the `Odometry` field holding the position
   (`pose.pose.position`, in the map frame);
2. the `ros2 topic hz` rate, which must agree with message count over duration from
   `ros2 bag info`;
3. the publisher's **reliability** in `ros2 topic info -v`; step 7 needs it.

If `ros2 topic hz` prints nothing, the replay has ended, or the terminals differ in
`ROS_DOMAIN_ID` or middleware.

## Step 2: Package Setup

```bash
mkdir -p ~/drive_monitor_ws/src && cd ~/drive_monitor_ws/src
ros2 pkg create --build-type ament_python --license Apache-2.0 drive_monitor \
  --dependencies rclpy nav_msgs autoware_vehicle_msgs std_msgs std_srvs
cd drive_monitor && mkdir -p launch config
```

```
drive_monitor/
├── package.xml
├── setup.py                        ← entry_points and data_files to edit
├── drive_monitor/                  the Python module: the nodes are files in it
│   ├── vehicle_monitor.py          ← to write
│   ├── dashboard.py                ← to write
│   └── sensor_echo.py              ← Step 7
├── launch/drive_monitor.launch.xml ← to write
└── config/params.yaml              ← to write
```

A file in the module `drive_monitor/drive_monitor/` is **not** runnable with `ros2 run`
until it is declared under `entry_points` in `setup.py`. To install the launch and
config directories, add `import os` and `from glob import glob` at the head of
`setup.py`, and to `data_files`:

```python
(os.path.join('share', package_name, 'launch'), glob('launch/*.xml')),
(os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
```

```bash
cd ~/drive_monitor_ws
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep drive_monitor
```

!!! tip "`source install/setup.bash` is per terminal"
    Repeat it in every terminal, and after any build that adds a file. With
    `--symlink-install`, edits to an existing `.py` file need no rebuild; a new file does.

## Step 3: The `vehicle_monitor` Node

![Anatomy of a node](../figures/labs/lab0/ros2-node.webp)

*Anatomy of a node: parameters are set by an operator, subscriptions are delivered by
the graph, a timer fires on its own, and `rclpy.spin()` calls them all; a callback is
never called by the node itself.*

A skeleton to start from:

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

        self.pub_distance = self.create_publisher(Float32, '/drive_monitor/distance', 10)
        # ... the other two publishers
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_odom, 10)
        # ... the VelocityReport subscription
        self.create_timer(1.0 / rate, self.publish)
        # Step 4: self.create_service(Trigger, '~/reset', self.on_reset)

    def on_odom(self, msg: Odometry):
        ...   # add the step from the previous position

    def publish(self):
        self.pub_distance.publish(Float32(data=float(self.distance)))
        # ...


def main():
    rclpy.init()
    rclpy.spin(VehicleMonitor())
```

- **Distance** is the sum of $\sqrt{\Delta x^2 + \Delta y^2}$ over consecutive
  `pose.pose.position`s: the path, not the straight line.
- **Speed** is `longitudinal_velocity` of `VelocityReport`.
- **`seconds_over`** sums the gaps between consecutive `VelocityReport`
  **`header.stamp`s**, adding a gap when the report that ends it is above the threshold.

!!! warning "Use `header.stamp`, never the wall clock"
    `time.time()` describes the replay, not the drive, so a clock-based figure is five
    times too small at `ros2 bag play -r 5`. Counting messages instead of integrating
    the gaps is the other common mistake.

Register it in `setup.py`; the name on the left is what `ros2 run` takes:

```python
entry_points={
    'console_scripts': [
        'vehicle_monitor = drive_monitor.vehicle_monitor:main',
    ],
},
```

Build, start the monitor, then play the bag **once** in another terminal:

```bash
ros2 run drive_monitor vehicle_monitor --ros-args -p speed_threshold:=2.4
ros2 bag play ~/drive_monitor_ws/drive_bag   # terminal 2
ros2 topic echo /drive_monitor/distance      # terminal 3
```

The distance climbs while the bag plays and stops when it ends. Read each figure after
exactly one pass (two plays report twice the distance). Then try
`ros2 bag play drive_bag -r 5`: the three figures must not change.

## Step 4: Reset Service

Add `~/reset` (`std_srvs/srv/Trigger`): zero the statistics, reply `success=True` and a
message naming what was cleared.

```bash
ros2 service list | grep reset
ros2 service call /vehicle_monitor/reset std_srvs/srv/Trigger
```

The distance must fall back to zero, so a second pass can be read without restarting.
A service rather than a topic, because the caller needs a reply confirming it was done.

## Step 5: Dashboard, Launch File and Parameters

`dashboard.py` subscribes to the three `/drive_monitor/...` topics and redraws a table
on a timer, computing nothing. It shows the threshold from a `speed_threshold` parameter **of its
own**, since a node reads only the parameters it declares. Register it beside the
monitor: `'dashboard = drive_monitor.dashboard:main',`. At the end of one pass:

```
  AutoSDV monitor           threshold 2.4 m/s
  --------------------------------------------
  distance           229.9 m
  max speed            4.0 m/s
  seconds over        40.9 s
```

`config/params.yaml`:

```yaml
vehicle_monitor:
  ros__parameters:
    speed_threshold: 2.4
    window_seconds: 90.0
    publish_rate_hz: 2.0
```

`launch/drive_monitor.launch.xml` starts both nodes and loads the file:

```xml
<launch>
  <arg name="speed_threshold" default="2.4"/>
  <node pkg="drive_monitor" exec="vehicle_monitor" name="vehicle_monitor">
    <param from="$(find-pkg-share drive_monitor)/config/params.yaml"/>
    <param name="speed_threshold" type="float" value="$(var speed_threshold)"/>
  </node>
  <node pkg="drive_monitor" exec="dashboard" name="dashboard" output="screen">
    <param name="speed_threshold" type="float" value="$(var speed_threshold)"/>
  </node>
</launch>
```

```bash
ros2 launch drive_monitor drive_monitor.launch.xml
ros2 launch drive_monitor drive_monitor.launch.xml speed_threshold:=8.0
```

The dashboard should report 2.4, then 8.0.

!!! warning "Four launch-file traps"
    - A ROS 2 *double* is `type="float"` in XML.
    - An XML comment may not contain two consecutive hyphens, so commenting out a
      `--flag` breaks the file (`not well-formed (invalid token)`).
    - `<param from="…"/>` must come **before** the override, or the file silently
      overwrites the command-line value.
    - Without `output="screen"` the dashboard's output goes to its log, not the terminal.

## Step 6: Recording and Replay

Record what your nodes publish while the drive plays through them. Three terminals:

```bash
ros2 launch drive_monitor drive_monitor.launch.xml   # 1
ros2 bag record -o ~/drive_monitor_ws/monitor_bag \
  /drive_monitor/distance /drive_monitor/max_speed /drive_monitor/seconds_over   # 2, before 3
ros2 bag play ~/drive_monitor_ws/drive_bag -r 5      # 3
```

Stop the recorder after the replay; `ros2 bag info monitor_bag` should show the three
topics with equal counts. Stop the launch and replay the new bag into a dashboard alone:

```bash
ros2 run drive_monitor dashboard
ros2 bag play ~/drive_monitor_ws/monitor_bag
```

The figures fill in as before, with no monitor and no vehicle. To a subscriber a replay
and a live publisher are the same, which is why you can develop against a bag at a desk.

## Step 7: QoS Mismatch Diagnosis

A sensor stub that publishes a speed at 20 Hz:

```python
# speed_sensor.py: run with: python3 speed_sensor.py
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

And a node that should echo it. Add it to the package as `sensor_echo.py`, register it,
rebuild:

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

Run both. The echo reports zero every second, while a third terminal shows traffic:

```bash
ros2 topic hz /sensing/speed_raw          # about 20 Hz: the traffic is real
ros2 topic info -v /sensing/speed_raw     # compare the two endpoints' QoS
```

Neither file is wrong by itself; the fault is in how the subscription *matches* the
publisher. Find it with `ros2 topic info -v`, fix `sensor_echo.py`, and write down what
each command reported, the cause, the change, and the two QoS profiles side by side.

??? note "The answer: open after you have found it yourself"
    ![A QoS mismatch](../figures/labs/lab0/ros2-qos.webp)

    The stub publishes `BEST_EFFORT`; the default subscription (`depth 10`) asks for
    `RELIABLE`. A reliable reader does not accept a best-effort writer, so DDS never
    joins them: the callback never fires, `ros2 topic hz` still shows traffic, and the
    only sign is rclpy's one-line warning naming `RELIABILITY`. The fix is
    `qos_profile_sensor_data` (or a `QoSProfile` with `reliability=BEST_EFFORT`) in
    `create_subscription`. A best-effort subscriber matches both kinds of publisher.
    Sensor drivers publish best-effort, so check this first when your subscriber hears
    nothing from a sensor.

## Troubleshooting

| symptom | cause, or remedy |
|---|---|
| `Package 'drive_monitor' not found` | this terminal was not sourced after the build, or the build failed |
| `ros2 run` cannot find an executable | the node is not under `entry_points` in `setup.py`, or a new file was added without a rebuild |
| every statistic stays at zero | the subscription never fires: check the topic name, then `ros2 topic info -v` at both ends |
| the distance is many times too large | two replays at once, or the node left running across two passes |
| `seconds_over` five times too small at `-r 5` | the wall clock instead of `header.stamp` |
| the distance too small, and the same fraction off in all three | the statistics windowed instead of cumulative |
| a topic named `drive_monitor/distance` appears under the node's namespace | the leading slash is missing |
| the dashboard prints nothing under `ros2 launch` | `output="screen"` missing |
| `ValueError: Got invalid type identifier 'double'` | `type="float"` for a double in XML |
| `speed_threshold:=8.0` has no effect | `<param from=…>` written after the override |
| a second terminal sees no topics | different `ROS_DOMAIN_ID` or middleware; in AutoSDV, enter the clone so direnv sets both |

## Results

A package that turns vehicle topics into derived quantities, with parameters, a service,
a launch file and a recording of its own output, and the habit of checking
`ros2 topic info -v` first when data does not arrive.
