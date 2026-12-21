# 7. ROS 2 Nodes, Topics and Launch

Write one small ROS 2 package that watches a recorded AutoSDV drive: it subscribes to
the car's state, works out how far it went and how fast, publishes those numbers, and
answers a reset request. Along the way you use the five mechanisms everything else in
AutoSDV is built from (**publish/subscribe, parameters, services, launch files, and
recording and replay**) on real vehicle topics, without touching Autoware itself.

| | |
|---|---|
| **You will** | inspect a recording, write a Python node with parameters, a timer and a service, a second node that displays it, a launch file, record your node's output and replay it, and diagnose a subscriber that receives nothing |
| **You need** | any AutoSDV machine (no car): [Recommended Installation](../getting-started/installation/recommended.md) or the [container](../running/container.md) |
| **Time** | about a day, spread over a week |
| **Builds on** | [Planning Simulation](../tutorial/02-planning-simulation.md), [Runtime Inspection](../concepts/inspecting.md), [Launch Files](../concepts/launch-files.md) |

## System Overview

![A played drive_bag feeds /localization/kinematic_state and /vehicle/status/velocity_status to vehicle_monitor, which publishes /lab0/distance, /lab0/max_speed and /lab0/seconds_over to the dashboard node and answers ~/reset from ros2 service call](../figures/diagrams/ros2-monitor.webp)

| node | subscribes | publishes |
|---|---|---|
| `vehicle_monitor` | `/localization/kinematic_state` (`nav_msgs/msg/Odometry`), `/vehicle/status/velocity_status` (`autoware_vehicle_msgs/msg/VelocityReport`) | `/lab0/distance`, `/lab0/max_speed`, `/lab0/seconds_over` (all `std_msgs/msg/Float32`) |
| `dashboard` | the three `/lab0/...` topics | the terminal |

| parameter (of `vehicle_monitor`) | type | default | meaning |
|---|---|---|---|
| `speed_threshold` | double | 3.0 | speed in m/s above which time counts toward `seconds_over` |
| `publish_rate_hz` | double | 2.0 | how often the three statistics are published |
| `window_seconds` | double | 30.0 | the span of recent history for any rolling figure the node logs, **not** for the published statistics |

`vehicle_monitor` also offers `~/reset` (`std_srvs/srv/Trigger`): it zeroes the three
statistics and replies `success: true` with a message naming what it cleared.

**The three statistics are cumulative** since the node started or was last reset: total
distance, greatest speed, total time above the threshold. A distance confined to the
last 30 s is not the distance the vehicle travelled.

## Step 0: Drive Recording

A recording stands in for the car: replaying it puts the topics back on the graph, and a
node that subscribes cannot tell the recording from the vehicle. Make one from the
planning simulator: start it as in [Planning Simulation](../tutorial/02-planning-simulation.md),
set a pose and a goal, and while the car drives:

```bash
ros2 bag record -o ~/lab0/drive_bag \
    /localization/kinematic_state /vehicle/status/velocity_status
```

Drive for a couple of minutes, through a few speed changes, then Ctrl-C the recorder
and stop the simulator. Keep this bag: every figure below is read from it, and you will
know its true distance and peak speed from the simulator's own route.

## Step 1: Bag Inspection

```bash
cd ~/lab0
ros2 bag info drive_bag          # duration, topics, message counts; publishes nothing
ros2 bag play drive_bag          # puts the messages back on the graph at the recorded rate
```

While it plays, in a second terminal, one command at a time:

```bash
ros2 topic list
ros2 topic info -v /localization/kinematic_state
ros2 topic echo /localization/kinematic_state --once
ros2 topic hz /vehicle/status/velocity_status
ros2 interface show autoware_vehicle_msgs/msg/VelocityReport
```

Write down three things before writing any code:

1. the message type on each topic, and the field of `nav_msgs/msg/Odometry` that holds
   the position (`pose.pose.position`, in the map frame);
2. the rate `ros2 topic hz` reports, against the message count divided by the duration
   from `ros2 bag info`; they must agree;
3. what `ros2 topic info -v` reports: publishers, subscribers, and the **reliability**
   the publisher offers. Step 7 compares this with a publisher that does not work.

If `ros2 topic hz` prints nothing, the replay has ended, or the two terminals are on
different `ROS_DOMAIN_ID`s or middleware.

## Step 2: Package Setup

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

Two things about this layout cause most first-week errors: `lab0_monitor/lab0_monitor/`
is the **module**, and a file there is **not** runnable with `ros2 run` until it is
declared under `entry_points` in `setup.py`. Install the launch and config directories
too: add `import os` and `from glob import glob` at the head of `setup.py`, and to
`data_files`:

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

!!! tip "`source install/setup.bash` is per terminal"
    Repeat it in every terminal, and after any build that adds a file. `Package
    'lab0_monitor' not found` almost always means this. With `--symlink-install`, edits
    to an existing `.py` file take effect without a rebuild; a new file still needs one.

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

        self.pub_distance = self.create_publisher(Float32, '/lab0/distance', 10)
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

- **Distance** is the sum, over consecutive `pose.pose.position`s, of
  $\sqrt{\Delta x^2 + \Delta y^2}$: the path, not the straight line from the start.
- **Speed** is `longitudinal_velocity` of `VelocityReport`.
- **`seconds_over`** is the sum of the gaps between consecutive `VelocityReport`
  **`header.stamp`s**: add a gap when the report that ends it is above the threshold;
  the first report adds nothing.

!!! warning "Use `header.stamp`, never the wall clock"
    The stamps describe the drive at any replay rate; `time.time()` describes the
    replay. A monitor that uses the clock is right at real time and five times too small
    at `ros2 bag play -r 5`. Counting messages instead of integrating the gaps is the
    other common mistake.

Register it in `setup.py`. The name on the left is what `ros2 run` takes:

```python
entry_points={
    'console_scripts': [
        'vehicle_monitor = lab0_monitor.vehicle_monitor:main',
    ],
},
```

Build, start the monitor, then play the bag **once** in another terminal and watch:

```bash
ros2 run lab0_monitor vehicle_monitor --ros-args -p speed_threshold:=2.4
ros2 bag play ~/lab0/drive_bag            # terminal 2
ros2 topic echo /lab0/distance            # terminal 3
```

The distance climbs while the bag plays and stops when it ends. Read each figure after
exactly one complete pass: the statistics are cumulative, so two plays report twice the
distance. Then try `ros2 bag play drive_bag -r 5`: the three figures must not change.

## Step 4: Reset Service

Add `~/reset` (`std_srvs/srv/Trigger`): zero the statistics, reply `success=True` and a
message naming what was cleared.

```bash
ros2 service list | grep reset
ros2 service call /vehicle_monitor/reset std_srvs/srv/Trigger
```

The point is a distance that really falls back to zero, so a second pass can be read
without restarting the node. **Why a service and not a topic?** A topic is a broadcast
with no answer; a service pairs a request with a reply, which is what you want when the
caller needs to know the thing was done.

## Step 5: Dashboard, Launch File and Parameters

`dashboard.py` subscribes to the three `/lab0/...` topics and redraws a table on a
timer. It computes nothing; every figure arrived over a topic. It shows the threshold
in use from a `speed_threshold` parameter **of its own**: a node reads only the
parameters it declares. Register it in `setup.py` beside the monitor:
`'dashboard = lab0_monitor.dashboard:main',`. For example, at the end of one pass of a recording:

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

`launch/lab0.launch.xml` starts both nodes and loads the file:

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

The dashboard should report 2.4, then 8.0.

!!! warning "Four launch-file traps, three of them cryptic"
    - A ROS 2 *double* is `type="float"` in XML; `type="double"` raises
      `ValueError: Got invalid type identifier 'double'`.
    - An XML comment may not contain two consecutive hyphens: commenting out a
      `--flag` makes the whole file unparseable (`not well-formed (invalid token)`).
    - `<param from="…"/>` must come **before** the override: written after it, the file
      overwrites the command-line value, silently.
    - Without `output="screen"` the dashboard runs correctly and shows nothing: a launch
      file sends a node's standard output to its log unless told otherwise.

## Step 6: Recording and Replay

Record what your nodes publish (not the vehicle) while the drive plays through them.
Three terminals:

```bash
ros2 launch lab0_monitor lab0.launch.xml                                     # 1
ros2 bag record -o ~/lab0/monitor_bag /lab0/distance /lab0/max_speed /lab0/seconds_over   # 2, before 3
ros2 bag play ~/lab0/drive_bag -r 5                                          # 3
```

Stop the recorder after the replay ends; `ros2 bag info monitor_bag` should show the
three topics with equal counts. Then stop the launch and replay the new bag into a
dashboard on its own:

```bash
ros2 run lab0_monitor dashboard
ros2 bag play ~/lab0/monitor_bag
```

The figures fill in exactly as before, with no monitor running and no vehicle anywhere.
To a subscriber a replayed recording and a live publisher are the same thing, which is
why you can develop against a bag at a desk and validate on the car later.

## Step 7: QoS Mismatch Diagnosis

Two small programs. A sensor stub that publishes a speed at 20 Hz:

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

Run both. The echo reports zero every second, while a third terminal says otherwise:

```bash
ros2 topic hz /sensing/speed_raw          # about 20 Hz: the traffic is real
ros2 topic info -v /sensing/speed_raw     # compare the two endpoints' QoS
```

Neither file is wrong by itself; the fault is in how the subscription *matches* the
publisher. Find it from `ros2 topic info -v`, fix `sensor_echo.py` in place, and write
down: what each command reported, the cause in one or two sentences, the exact change,
and the two QoS profiles side by side.

??? note "The answer: open after you have found it yourself"
    ![A QoS mismatch](../figures/labs/lab0/ros2-qos.webp)

    The stub publishes `BEST_EFFORT`. The default subscription (`depth 10`) asks for
    `RELIABLE`. A reliable reader will not accept a best-effort writer, so DDS never
    joins them: the subscription is created, the callback never fires, `ros2 topic hz`
    keeps reporting traffic, and nothing logs an error because nothing failed, apart
    from rclpy's one-line warning naming the incompatible policy, `RELIABILITY`. The fix
    is one argument, `qos_profile_sensor_data` (or a `QoSProfile` with
    `reliability=BEST_EFFORT`) in `create_subscription`. The rule is one-way: a
    best-effort subscriber matches both kinds of publisher, so asking for best effort
    only adds matches. Sensor drivers publish best-effort on purpose, which is why this
    is the first thing to check when a subscriber of yours hears nothing from a sensor.

## Troubleshooting

| symptom | cause, or remedy |
|---|---|
| `Package 'lab0_monitor' not found` | this terminal was not sourced after the build, or the build failed |
| `ros2 run` cannot find an executable | the node is not under `entry_points` in `setup.py`, or a new file was added without a rebuild |
| every statistic stays at zero | the subscription never fires: check the topic name, then `ros2 topic info -v` at both ends |
| the distance is many times too large | two replays at once, or the node left running across two passes |
| `seconds_over` five times too small at `-r 5` | the wall clock instead of `header.stamp` |
| the distance too small, and the same fraction off in all three | the statistics windowed instead of cumulative |
| a topic named `lab0/distance` appears under the node's namespace | the leading slash is missing |
| the dashboard prints nothing under `ros2 launch` | `output="screen"` missing |
| `ValueError: Got invalid type identifier 'double'` | `type="float"` for a double in XML |
| `speed_threshold:=8.0` has no effect | `<param from=…>` written after the override |
| a second terminal sees no topics | different `ROS_DOMAIN_ID` or middleware; in AutoSDV, enter the clone so direnv sets both |

## Results

A working package that turns vehicle topics into derived quantities, with parameters, a
service, a launch file and a recording of its own output, and the habit of checking
`ros2 topic info -v` before reading code when data does not arrive. The same pieces, at a
larger scale, are what every later chapter drives.
