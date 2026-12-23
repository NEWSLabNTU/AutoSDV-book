# 2. Planning Simulation

The planning component, on its own. There are no sensors, no localization and no
perception: you tell the vehicle where it is and where to go, and it plans a route,
turns it into a trajectory, and follows it. Because the pose is *given*, anything that
goes wrong is a planning decision. It needs no GPU, no rosbag and no sensors.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls style="width: 100%; border-radius: 8px;">
    <source src="../../figures/planning_sim_video/planning-sim.webm" type="video/webm">
  </video>
  <figcaption>The whole page, end to end: launch it from the repository root, place the vehicle, give it a goal, engage, and watch it drive there.</figcaption>
</figure>

## Launch

```bash
source /opt/autoware/1.5.0/setup.bash
source install/setup.bash

play_launch launch autosdv_launch planning_simulator.launch.xml \
  map_path:=$PWD/data/COSS-map-planning \
  vehicle_model:=autosdv_vehicle \
  sensor_model:=autosdv_sensor_kit
```

Every launch in this book has this shape: `play_launch launch`, a ROS 2 package, a
launch file in it, then `name:=value` arguments. The grammar is that of `ros2 launch`,
which you can substitute ([why this book uses `play_launch`](./06-play-launch.md)).

The three arguments are the whole configuration: the map, the vehicle description and
the sensor kit description. The package `autosdv_launch` is AutoSDV's copy of
Autoware's `autoware_launch`. `vehicle_model:=autosdv_vehicle` supplies the real car's
dimensions, steering limits and planning settings, so the trajectories are ones this
car could follow.

??? note "The `just` shortcut"

    ```bash
    just coss planning-sim
    ```

    The same command with `--web-addr 0.0.0.0:8081` added. Once you are past
    this tutorial, use it.

On a desktop machine the launcher reports all nodes ready in a second or two, and RViz
is usable within about a minute.

## RViz Layout

![RViz at startup, with the COSS Park map loaded and no vehicle placed](../figures/simulation/planning-01-startup.png)

- **The toolbar**, along the top. You will use **`2D Pose Estimate`**,
  **`2D Goal Pose`** and **`2D Dummy Car`**.
- **The AutowareStatePanel**, on the left: the thing to watch. At startup it reads:

    | Field | At startup |
    |---|---|
    | Autoware Control | on |
    | *(mode buttons)* | `Auto` `Local` `Remote` `Stop`, with `Stop` selected |
    | Routing | **Unknown** |
    | Localization | **Uninitialized** |
    | Motion | Moving |
    | MRM State / Behavior | Inactive |

- **The 3-D view**, in the middle: the COSS Park lanelet map, white lines for lane
  boundaries. There is no vehicle until localization is initialized.
- **The Displays panel**, on the right: one group per pipeline component, named as
  [the topics are](../concepts/autoware-conventions.md).

## Step 1: Initial Pose

Click **`2D Pose Estimate`**, then **click and drag** on the map: the click sets the
position, the drag direction the heading. Release.

![After setting the initial pose: Localization Initialized, gear D](../figures/simulation/planning-02-pose-set.png)

| Field | Before | After |
|---|---|---|
| Localization | Uninitialized | **Initialized** ✓ |
| Routing | Unknown | **Unset** |
| Motion | Moving | **Stopped** |
| gear | `P` | **`D`** |

Watch the panel rather than the map: every step shows up there first, and when
something fails it is nearly always a field that did not change.

!!! note "There is also an `Initialize with GNSS` button"

    It is for a real vehicle outdoors with a fix. In simulation there is no GNSS, so
    place the pose by hand.

## Step 2: Goal Pose

Click **`2D Goal Pose`**, then click and drag elsewhere on the road; the drag sets the
heading on arrival. Two things appear:

- **The route**: the sequence of lanes to the goal, computed once from the lanelet map.
- **The trajectory**: the path with speeds along it, recomputed continuously. The
  controller follows this.

`Routing` becomes **Set**.

![A goal set: the route drawn along the lanes, Routing Set](../figures/simulation/planning-03-goal-set.webp)

### Missing Route

A refused goal says nothing: `Routing` simply stays `Unset`. Two causes:

- **The goal was not inside a lanelet.** It must fall within a lane the map defines,
  a narrower target than it looks. Heading is forgiving (about ±45°), so click closer
  to the middle of a lane, not on its boundary.
- **The stack was not ready.** The mission planner refuses goals for about a minute
  after launch. Wait and click again.

!!! tip "A goal that is known to work"

    This pair gives a 28.4 m drive at up to 3.12 m/s, arriving within 0.1 m.

    | | x | y | heading |
    |---|---|---|---|
    | initial pose | −1.84 | −8.28 | ≈ 175° |
    | goal | −27.9 | −4.4 | ≈ 135° |

    The coordinates are metres in the `map` frame (see [Map and Rosbag
    Data](./05-map-and-rosbag.md)). Placing them by eye within a metre is enough.

## Step 3: Autonomous Driving

Click **`Auto`** in the AutowareStatePanel. The vehicle follows the trajectory, the
speedometer rises, and `Motion` becomes `Moving`.

![Driving in Auto: Motion Moving, the speedometer reading 13 km/h](../figures/simulation/planning-04-driving.webp)

**If the first click does nothing, click again.** Engaging is silently refused for a
second or two after the route is set, while the operation mode changes. If it still
will not move, read the panel: `Routing | Unset` means no goal took,
`Localization | Uninitialized` means step 1 did not.

## Experiments

### Dummy Obstacles

Select **`2D Dummy Car`** and click on the road ahead of the vehicle. The **route does
not change**, but the **trajectory** does: the vehicle slows, stops or steers around
it. `2D Dummy Pedestrian` and `2D Dummy Bus` work the same way with other footprints
and rules.

### Goal Changes While Driving

Set a new `2D Goal Pose` mid-drive. The route replans from the current position.

### Pipeline Topics

```bash
source /opt/autoware/1.5.0/setup.bash && source install/setup.bash

ros2 topic echo /planning/scenario_planning/trajectory --once
ros2 topic echo /control/command/control_cmd --once
ros2 topic hz /control/command/control_cmd
```

The trajectory is the planner's output; the control command is what the controller
derived from it, and on a real car it reaches the actuators. The topic prefix names
the producing component; see
[Autoware Pipeline and Topic Names](../concepts/autoware-conventions.md).

## Stopping

`Ctrl-C` in the `play_launch` terminal, then confirm nothing is left:

```bash
ros2 node list    # should be empty
```

## Limits of the Planning Simulation

- **Localization**: you asserted the pose; no sensor had to find it
- **Perception**: obstacles appeared because you clicked, perfectly known
- **Sensing**: no driver ran, no point cloud existed

The next page puts those three back, fed by a recording of a real drive.

**Next:** [3. Logging Simulation](./03-logging-simulation.md)
