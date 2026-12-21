# 11. Point-Cloud and Lanelet Maps

Build the map the car will later drive on: record a drive, turn it into a point cloud
with GLIM, and draw a lane loop on it. The point cloud is what the car localizes
against; the lane loop is what it plans along.

This is the standard Autoware order of work, scaled down to a corridor: **a map
first, then localization on it, then planning and driving.**
[Tutorial 12](12-localize-on-the-map.md) measures localization on this map, and
[Tutorial 13](13-ndt-lap.md) drives the loop you draw here.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../figures/labs/lab3/mapping-drive.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../figures/labs/lab3/mapping-drive.webm" type="video/webm">
  </video>
  <figcaption>The mapping drive (3× speed): the car is steered by hand with the transmitter at walking pace, twice round the corridor, while the laptop records.</figcaption>
</figure>

| | |
|---|---|
| **You will** | record a mapping bag, build a point-cloud map, draw and check a clockwise lanelet loop |
| **You need** | an AutoSDV car with a 3-D LiDAR and a ZED X Mini camera (its IMU is used); a transmitter; a corridor or room you can drive a loop in; a browser for [Vector Map Builder](vector-map-builder.md) |
| **Off the car** | Steps 2 and 3 run on any AutoSDV machine: [Recommended Installation](../getting-started/installation/recommended.md), plus GLIM with `./setup.sh --run --only glim`. An NVIDIA GPU makes GLIM much faster |
| **Time** | one session on the car for the drive (~30 min), then a few hours at a desk |
| **Builds on** | [Maps](../guides/maps.md), [Localization Methods](../guides/localization-methods.md), [Logging Simulation](../tutorial/03-logging-simulation.md) |

## Commands and Folders

Every step is a `just map` recipe. `just --list map` shows them all, and each one prints
or wraps a tool of the package `autosdv_map_tools`. Run them **from the root of your
AutoSDV clone**, in a terminal where `direnv` has loaded the clone's `.envrc`:

```bash
cd ~/AutoSDV          # wherever your clone is; direnv loads .envrc on entry
just --list map
```

!!! warning "direnv, not a setup file"
    `.envrc` also selects the ROS 2 middleware. A terminal that sourced
    `install/setup.bash` by hand instead cannot see the nodes started from the other
    terminals.

Two folders matter:

| folder | holds |
|---|---|
| `rosbags/` in the clone | recordings, and GLIM's output beside each one. Git ignores it |
| the **map folder** | your finished map: `pointcloud_map.pcd`, `lanelet2_map.osm`, `map_projector_info.yaml`. Keep it anywhere; this tutorial uses `$HOME/maps/corridor` |

**Which car.** The commands below name `car_b`. Put your own instance there
(`car_a`, `car_c`, or one of your own under `individual_params`): it selects the car's
sensors and calibration.

## Step 0: Loop and Start Mark

Choose a closed loop the car can drive: a corridor round a courtyard, or a room with
furniture moved aside. Then tape a **start mark** on the floor: a T whose stem points
along the loop, clockwise seen from above.

The start mark matters because **GLIM fixes the map's coordinate frame where the
recording begins**: the origin (0, 0, 0) is the IMU's position at the first LiDAR
scans, z points up, and the horizontal axes are the LiDAR's at that moment. Start the
recording on the mark, and the map origin is the mark, which is also where every lap
starts in Tutorial 13.

<figure markdown>
  ![The example map from above](../figures/labs/lab3/example_map_lanelets.webp){ width="560" }
  <figcaption>What you are building: a corridor round an inner courtyard, mapped with these steps, with a clockwise loop of four straights (blue) and four corners (orange). The red dot is the map origin, on the start mark; the dark cross-line 0.5 m behind it is the start boundary of Step 3.</figcaption>
</figure>

## Step 1: Mapping Drive Recording

1. **Check both batteries.** Place the car on the start mark: the rear axle over the
   cross of the T, the car pointing along the stem.
2. **Terminal 1: the sensors.** The LiDAR, the ZED's IMU, the wheel speed and the
   car's transforms. Nothing drives the motor; you steer with the transmitter.

    ```bash
    just map stack car_b
    ```

    The sensors are up when the LiDAR topic reads about 10 Hz:
    `ros2 topic hz /sensing/lidar/iv_points` for a Robin-W,
    `/sensing/lidar/velodyne_points` for a VLP-16.

3. **Terminal 2: the recording, with the car still on the mark.** The bag goes to
   `rosbags/map_<date>_<time>`.

    ```bash
    just map record --vehicle-id car_b
    ```

4. **The drive:**

    1. keep the car still on the mark for **10 s**;
    2. drive round the loop at walking pace (**no faster than 0.8 m/s**) and close
       the loop **at least twice**;
    3. stop, and keep the car still for **10 s**;
    4. Ctrl-C the recording in terminal 2.

    The still periods let GLIM estimate gravity and the IMU's biases; driving the
    loop twice gives it *loop closures*, which remove the drift that builds up along
    the way.

5. **Read the check before you leave.** When the recording stops, the bag is checked at
   once:

    ```text
    PASS  LiDAR topic                         /sensing/lidar/iv_points: 1932 scans
    PASS  LiDAR intensity and per-point time  fields x y z intensity ...
    PASS  IMU >= 100 Hz                       /sensing/camera/zedxm/imu/data: 199 Hz
    PASS  TF links LiDAR and IMU              robin_w <-> zedxm_imu_link, ...
    PASS  duration >= 60 s                    196 s
    PASS  speed <= 0.8 m/s                    max 0.60 m/s
    PASS  still >= 8 s at start and end       start 14 s, end 12 s

    rosbags/map_20261120_101500: usable for mapping
    ```

    Every line must read `PASS`; otherwise drive again. Re-driving now costs five
    minutes; discovering a bad bag after GLIM has run costs the session. To check a bag
    again later, use `just map check-bag rosbags/map_20261120_101500`.

6. Ctrl-C terminal 1.

<div class="grid" markdown>

![The mapping drive along the railing](../figures/labs/lab3/mapping-drive-railing.webp)

![The mapping drive at a corner](../figures/labs/lab3/mapping-drive-corner.webp)

</div>

## Step 2: Point-Cloud Map with GLIM

### 2.1 GLIM Mapping

```bash
just map glim rosbags/map_20261120_101500
```

GLIM plays the bag, optimizes the map and quits. The recipe reads everything it needs
from the bag: which LiDAR it is, and where the IMU sits relative to it. The result goes
beside the bag:

| file in `rosbags/map_20261120_101500_glim/` | what it is |
|---|---|
| `raw_map.pcd` | the full map, with intensity |
| `glim_report.yaml` | the inputs, timings, point count and size of the map |
| `glim_run.log` | GLIM's own output, for when it fails |

It runs a little faster than real time on a desktop GPU and slower on the car. Add
`--cpu` after the bag to run without CUDA.

Check two things in what it prints:

- **The `T_lidar_imu` line names the bag as its source.** A
  `WARNING: T_lidar_imu is identity` means the bag has no transform between the LiDAR
  and the IMU, and the map is not to be trusted.
- **The size matches the place you drove.** The last lines give the point count and
  the extent in metres.

??? tip "A look at the map in GLIM's viewer"
    Run the recipe with `--keep-dump`, then open the dump on a graphical desktop and
    answer **No** to *Do optimization?*; the map is already optimized:

    ```bash
    just map glim rosbags/map_20261120_101500 --keep-dump
    ros2 run glim_ros offline_viewer --map_path rosbags/map_20261120_101500_glim/glim_dump
    ```

    ![The corridor map in GLIM's viewer](../figures/labs/lab3/glim_export_1_menu.webp)

    *File*, *Save*, *Export Points* writes a `.ply` file, which the next step also
    accepts. If the window stays black on a VNC desktop, put `vglrun -d egl` in front
    of the command.

### 2.2 Downsampling

GLIM's map has far more points than Autoware needs. Keep one point per 0.1 m voxel and
write the result to the map folder:

```bash
just map downsample rosbags/map_20261120_101500_glim/raw_map.pcd $HOME/maps/corridor --voxel 0.1
```

It creates the folder if needed and writes two files:

- `pointcloud_map.pcd`, in the plain binary format Autoware's map loader reads;
- `map_projector_info.yaml` with `projector_type: Local`. It tells Autoware the lanelet
  coordinates are the point cloud's own x and y, with no latitude or longitude
  anywhere, which is what you want indoors.

The recipe also prints the new file's size, and fails above 50 MB. The example
corridor, about 1.6 million points from GLIM, comes to under 1 MB. A larger voxel loads
faster but averages away the detail NDT matches against.

## Step 3: Lanelet Loop

The loop is a **lanelet2 map**: a chain of *lanelets* (lane sections between a left
and a right boundary), each the successor of the one before. Autoware's planner routes
along that chain. You draw it in TIER IV's browser-based **Vector Map Builder**; the
[Vector Map Builder page](vector-map-builder.md) shows every operation with
screenshots.

1. Load `$HOME/maps/corridor/pointcloud_map.pcd` and create a lanelet map with the **Local
   projector**.
2. **Draw a closed clockwise loop**: the straights first, then each corner with
   *Add Joint Lanelet*.
3. **Put a lanelet boundary 0.4-0.6 m behind the start mark** (aim for 0.5 m) by
   splitting the straight through the origin.
4. **Give every lanelet a speed limit** of at most 10 km/h.
5. **Export** the map and save it as `$HOME/maps/corridor/lanelet2_map.osm`.

### Loop Design

The car follows the lanelets, and Autoware treats every wall, railing and pillar near
them as an obstacle. Four properties decide whether it can drive your loop:

![Four ways to draw a corner](../figures/labs/lab3/loop-design.webp)

- **Follow the middle of the corridor.** A centreline close to a wall puts the wall
  inside the planner's margins, and the car refuses to move.
- **Match the lane's width to the corridor's free width**, less a small margin from
  each wall. A narrow lane in a wide corridor leaves the car almost no room before it
  counts as out of its lane.
- **Round the corners generously.** End each straight 1.5-2 m before the corner so the
  joint lanelet forms a wide arc; the car cannot steer through a sharp one.
- **Keep the loop clear of fixed objects**: pillars, doors, furniture at the edge.

!!! info "Why the start boundary"
    Tutorial 13 drives a whole lap from **one goal**, set about 1.0 m *behind* the start.
    Autoware cannot route to a goal behind the car inside the car's own lanelet (it
    would plan the few decimetres backwards and never leave), so the goal must lie in
    the lanelet *before* the start's. A boundary 0.4-0.6 m behind the start puts it
    there, with room to spare.

### Loop Check

```bash
just map check-lanelet $HOME/maps/corridor --direction cw --start-boundary
```

```text
  requirement     result  measured                    reason
  loop            PASS    9 lanelets, 97.8 m
  direction       PASS    cw, signed area -645.4 m^2
  speed limits    PASS    10-10 km/h
  start boundary  PASS    0.50 m behind the origin
  hint: the map origin (the start mark) projects onto lanelet 246, 0.50 m past ...
  hint: the loop leaves the start mark towards the map's +x (heading -3 deg): ...
  hint: good, the start lanelet begins 0.4-0.6 m behind the start mark
  hint: a goal 1 m behind the start falls in lanelet 176, the previous one: good

PASS
```

| requirement | passes when |
|---|---|
| **loop** | the lanelets form one closed chain by successor relations |
| **direction** | the loop turns the way `--direction` names. Without the option either way passes; use `--direction ccw` for a counter-clockwise loop |
| **speed limits** | every lanelet's limit is above 0 and at most 10 km/h |
| **start boundary** | a boundary lies 0.4-0.6 m behind the origin, and the origin is within 1 m of the loop. Checked only with `--start-boundary` |

Read the **start direction** hint: it names the map axis the loop leaves the start
mark along. GLIM aligns the map with the LiDAR, so on one map the car starts facing
+x and on another -x; every *2D Pose Estimate* from now on drags in that direction.

The check reads the map file only. [Tutorial 13](13-ndt-lap.md#simulator-rehearsal)
drives the loop in simulation.

### Speed Limit Changes

You can change the limits later without opening the editor:

```bash
just map lanelet-speed $HOME/maps/corridor                            # list them
just map lanelet-speed $HOME/maps/corridor --corners 4 --straights 8  # set them, km/h
```

Autoware reads the map when it starts, so restart the stack after a change.

## Results

```
$HOME/maps/corridor/
    pointcloud_map.pcd          GLIM's map, 0.1 m voxels
    lanelet2_map.osm            the clockwise loop, Local projector
    map_projector_info.yaml     projector_type: Local
    map_tools.yaml              a record of how the map was made
```

Keep a copy of this folder and of the mapping bag; the next tutorial plays the bag back.

Next, [Tutorial 12](12-localize-on-the-map.md) measures how well the car localizes on it.

## Troubleshooting

| symptom | probable cause, or remedy |
|---|---|
| *No such file*, packages not found, or nodes run but every topic is empty | the terminal is not in the clone's root, `.envrc` is not allowed (`direnv allow`), or the clone is not built |
| The bag check fails *still … at start and end* | the car moved during a still period, or Ctrl-C came too long after the last one |
| The bag check fails *speed* | the drive exceeded 0.8 m/s somewhere; drive slower |
| `just map glim`: *GLIM exited without a dump* | read the log tail it prints. If CUDA failed, add `--cpu`; if DDS would not start, run `./setup.sh --run --only cyclonedds-sysctl` |
| GLIM's map is doubled, bent or smeared | the drive lacked still periods or closed loops, or was too fast |
| `just map downsample`: *over the limit* | use a larger `--voxel` |
| The check fails *direction* | the lanelets point the other way round: reverse every one, or pass the direction you meant |
| The check fails *loop* | a lanelet has no successor: a corner is missing, or two lanelets do not share an end and a start |
| The check fails *start boundary* | split the straight through the start mark 0.5 m behind the origin; if the origin is *off the loop*, the loop misses the start mark or the recording did not begin on it |
| The loop check finds no map | the browser saved it as `lanelet2_maps.osm`; rename it to `lanelet2_map.osm` |
| No node starts on a workstation; DDS buffer errors | the workspace's CycloneDDS profile asks for 10 MB socket buffers: `sudo sysctl -w net.core.rmem_max=10485760` |
