# 16. ArUco Localization and Waypoint Pursuit

Put printed ArUco boards around a hall, survey them into a map with one drive, and let
the car drive a taped U-turn route localized by those boards alone. In place of
Autoware's planning, AutoSDV's waypoint follower
([`src/planning/autosdv_waypoint_follower`]([[ autosdv_src ]]/src/planning/autosdv_waypoint_follower)) follows a list of waypoints by pure pursuit. It needs no
point-cloud map and no lanelets, so it is quick to set up in any hall.

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../figures/labs/lab2/uturn-phone.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../figures/labs/lab2/uturn-phone.webm" type="video/webm">
  </video>
  <figcaption>The U-turn driven autonomously at 0.8 m/s (real time). The car localizes on the six surveyed boards only: no LiDAR, no map of the room.</figcaption>
</figure>

| | |
|---|---|
| **You need** | an AutoSDV car with a ZED X Mini camera; four to six printed boards; a hall with about 8 × 6 m of free floor; floor tape; a transmitter and a person to hold it |
| **Time** | half a session to place and survey the boards; then as many runs as the batteries allow |
| **Builds on** | [Tutorial 9](09-drive-the-vehicle.md), [Localization Methods](../guides/localization-methods.md), [On the Vehicle](../running/on-the-vehicle.md) |

## ArUco Localization Pipeline

The camera sees a board, Autoware's `ar_tag_based_localizer` turns the board's known pose
in the map into a pose for the car, and the EKF fuses those fixes with wheel speed and
the gyroscope, carrying the pose on odometry between sightings.

![ArUco flow: the ZED image and the marker map feed ar_tag_based_localizer, the ZED IMU and hall sensor feed gyro_odometer, both fuse in the EKF to /localization/kinematic_state, which with path.csv drives the path tracker and the vehicle interface](../figures/diagrams/aruco-flow.webp)

Two consequences shape the chapter:

- **The localizer rejects a fix more than 1.0 m from the EKF's pose**, so the EKF must
  start close to the truth. `start_pose_init` seeds it from the route's start box:
  always start the car in the box, pointing along the route.
- **The car stops itself when localization is lost.** The `localization_monitor` node
  raises a [minimum risk manoeuvre](../guides/mrm.md) after 5 s without an accepted board
  fix, or when the car is more than 0.8 m off the path, and the car brakes. Place boards
  so that never happens.

## Step 0: Board Printing

The localizer reads the `DICT_5X5_1000` family. Print each board as large as you can
(ours are 600 mm plates) with a white margin round the black square, and mount it rigid
and flat; a curled board is a bent measurement.

```python
# pip install "opencv-contrib-python>=4.7"
import cv2
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
for i in (10, 11, 14, 15, 16, 19):                  # any IDs, each used once
    img = cv2.aruco.generateImageMarker(d, i, 1400) # the black square, 1400 px
    img = cv2.copyMakeBorder(img, 200, 200, 200, 200, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(f"aruco_{i}.png", img)
```

**Measure the black square** after printing, edge to edge of the black, not the plate.
That number, `marker_size`, scales every distance in the map: a board printed at 0.48 m
and declared 0.4667 m puts every board 3 % too far away. The default is our boards'
0.48 m (`autosdv_aruco_localization/config/boards.yaml`); give your own with
`marker_size:=` on the survey.

## Step 1: Route and Board Placement

A route is a folder: `route.yaml` (speed, laps, start box, boards), `path.csv` (the
waypoints) and the marker map made from them. Generate one from its size:

```bash
cd ~/AutoSDV
just waypoint make-uturn 1.1            # a dry run: prints the route and the board table
just waypoint make-uturn 1.1 --write    # writes routes/uturn
```

This is a 2 m straight, a right U-turn of radius 1.1 m and 2 m straight back: 7.45 m in
all, the legs 2.2 m apart centre to centre, at 0.8 m/s. The command also prints a board
layout (four boards for this route), measured from the start box; the IDs in it are
placeholders, since the survey reads the real ones. Tape a start box for the car and a
stop line level with it.

![The U-turn route from above](../figures/labs/lab2/uturn-route.webp)

*The route from above, with a hand-placed layout of six boards, each drawn the way it
faces. It fits a smaller floor (about 6 × 4 m) than the generated four-board layout.*

<div class="grid" markdown>

![The field from the start box](../figures/labs/lab2/field-overview.webp)

![The field from the far end](../figures/labs/lab2/field-overview-far.webp)

</div>

<div class="grid" markdown style="grid-template-columns: repeat(3, 1fr);">

![The start box](../figures/labs/lab2/field-start-box.webp)

![The stop line](../figures/labs/lab2/field-stop-line.webp)

![Boards seen from the start box](../figures/labs/lab2/field-car-view.webp)

</div>

*An example field: the taped route with the start box and stop line, and the boards
seen from the car's start position.*

Use the printed table, or place boards by eye so that the car sees **at least two from
the start box, one at the stop line, and one all through the U-turn**. A board counts
when it is wholly in the image, at most about 5 m away, and not too oblique. Stand them
on the floor facing the route, slightly tilted back, not flat against a far wall.

Other sizes, and a straight test route beside the U-turn:

```bash
just waypoint make-uturn 1.5 --leg 3 --write   # radius 1.5 m, 3 m legs; replaces routes/uturn
just waypoint make-straight 3 --write          # routes/straight_3m, on the same start box and boards
```

The shipped route `hall_demo`, a 10 × 4 m oval, has made-up board positions: survey your
own before using it.

### Rehearsal without the Car

The vehicle bench runs the same stack on a workstation, with a model in place of the
car's motor, wheel sensor and camera:

```bash
just waypoint bench route_dir:=$PWD/routes/uturn    # terminal 1
just waypoint preflight                             # terminal 2: ready?
just waypoint engage                                # the simulated car drives the route
```

Add `camera:=mock` in terminal 1 to have the boards drawn into camera images and read by
the real localizer.

## Step 2: Board Survey

One slow drive past every board builds the map. Name the origin board and your car's
instance:

```bash
just aruco-map survey 19 vehicle_id:=my_car --align
```

`my_car` is your car's instance folder; see [Sensor Bring-up](08-bring-up-sensors.md) or
[On the Vehicle](../running/on-the-vehicle.md).

1. **Scan.** Push or drive the car slowly (about 0.3 m/s) past every board, from two or
   three positions each, turning toward groups so several share a frame. End where you
   started if you can. The log names each new board. Press Ctrl-C: the survey solves a
   bundle adjustment of every keyframe and board.
2. **Align** (`--align`). The survey is in the origin board's frame; the route's frame
   has the start box at the origin and the first leg along +x. Put the car in the start
   box facing along the first leg; at `READY`, drive straight along it for 2 m or more,
   stop, Ctrl-C. The fitted line becomes +x.

The result is `surveys/<date>_<time>/`, with `surveys/latest` pointing at it:

| file | holds |
|---|---|
| `route.yaml` | the boards (`x, y, z, yaw, pitch, roll`), `marker_size`, `dictionary`, `start_pose` |
| `lanelet2_map.osm` | one lanelet2 `pose_marker` polygon per board, what the localizer reads |
| `survey_report.yaml` | per board: views, reprojection error, 1σ position and yaw; flags a board seen under 3 times, over 5 cm or 1° uncertain, or tilted over 10° |
| `align_report.txt` | how straight the alignment drive was, and what that means for the heading |
| `survey_data.npz` | the recording: `just aruco-map solve DIR` re-solves it without the car |

Read `survey_report.yaml` before moving on: a flagged board is worth another pass. A
wrong `marker_size` is fixed without the car: `just aruco-map solve DIR marker_size:=0.48`.
The survey frame is documented in AutoSDV's [`docs/guides/aruco-map.md`]([[ autosdv_src ]]/docs/guides/aruco-map.md).

### Survey and Route Combination

Combine the aligned survey (where the boards really stand) with `routes/uturn` (the
path) into the folder the car will drive:

```bash
python3 -c "from autosdv_marker_survey.align import write_route_map; \
    write_route_map('surveys/latest', 'routes/uturn', 'routes/uturn_surveyed')"
```

It refuses an unaligned survey. Run it again after every new survey; any route taped from
the same start box combines with the same survey.

!!! note "What has been tested"
    The commands as written were tested on recordings and on the bench; the survey and
    alignment last ran on a car with an earlier version of them. Do not skip Step 3.

## Step 3: Manual Localization Check

Before anything drives itself, drive by hand and watch where the localizer puts the car.
The actuator runs as a dry run, so nothing in this stack can move the car:

```bash
just waypoint loc-check routes/uturn_surveyed vehicle_id:=my_car
```

(`just aruco-map check vehicle_id:=my_car` is the same check on `surveys/latest`, without
a route.) Start in the start box, then push the car or drive it by transmitter along the
route and a little off it.

![loc_check in RViz](../figures/labs/lab2/loc-check-rviz.webp)

*RViz with the `loc_check` layout: the camera's detections (left), the surveyed boards
with their IDs, the route in white, the localized trail in red and the board fixes.*

It logs a summary every 10 s and appends one to `loc_check_summary.txt` in the route's
folder at the end: the fix rate, the longest stretch without a fix, how far each fix
lands from the EKF's odometry, and the distance from the route. Anywhere the trail runs
on odometry for more than a couple of seconds needs another board.

## Step 4: Speed Controller Check

Holding 0.8 m/s through a tight U-turn needs a tuned speed controller. Do
[Tutorial 9](09-drive-the-vehicle.md) on this car first; the car's
`individual_params/config/<car>/autosdv_vehicle/speed_controller.param.yaml` it produces
is what this chapter drives with.

The waypoint launch gives the controller a different time step than the step test
(`speed_controller_dt_source`: `loop` here, `velocity_report` there), which makes the
same `ki_speed` act weaker. If a good chapter-9 tuning is slow to reach 0.8 m/s here, add
`speed_controller_dt_source:=velocity_report` to the launch in Step 5. If the speed curves
of Step 6 show a surge after the U-turn, as the steering load releases, lower `ki_speed`
or `integral_limit` in that file.

## Step 5: Route Run

!!! danger "Safety"
    - **Someone holds the transmitter for every run** and can take over at any moment by
      switching to manual. Engage only when they say so.
    - **Nobody stands on the route** while the car is engaged. Never reach for a moving
      car.
    - **Check both batteries before every run**: swap a LiPo at 3.9 V per cell: the
      computer's 6-cell pack at 23.4 V, the motor's 3-cell at 11.7 V. A weak pack
      weakens the motor and drifts the speed measurement.

Place the car in the start box, pointing along the route. Use two SSH sessions on the
car (see [Remote Access](#remote-access)), each inside `tmux`, so a dropped connection
does not end them.

**Terminal 1: the stack.** With a display on the car, `live_view:=true` opens RViz with
the route, the trail and the board fixes, and `rviz:=false` keeps Autoware's own RViz
closed:

```bash
cd ~/AutoSDV
just waypoint stack my_car route_dir:=$PWD/routes/uturn_surveyed rviz:=false live_view:=true
```

**Terminal 2: checks, recording, start.**

1. With the car still, check the localization in the start box, then the whole stack:

    ```bash
    just waypoint camera-check routes/uturn_surveyed    # 20 s: fix rate, spread, each board against the survey
    just waypoint preflight                             # nodes, rates, fixes, start box, TF, MRM, mode
    ```

    Do not go on while the preflight prints a `FAIL`; it names the check.

2. Start the recorder in a third terminal. It asks the running stack which route it
   drives and writes `rosbags/waypoint_uturn_1`:

    ```bash
    ros2 run autosdv_waypoint_follower record_waypoint_run --car my_car --name uturn_1
    ```

3. When the person with the transmitter says so:

    ```bash
    just waypoint engage
    ```

    The car drives the route and stops at the stop line by itself.

4. Leave autonomous mode, then Ctrl-C the recorder, then the stack:

    ```bash
    just waypoint disengage
    ```

For another run without restarting the stack, put the car back in the box, run
`just waypoint reinit` (the pose) and `just waypoint restart-run` (the route), then the
preflight again.

While engaged, the stack brakes the car on:

| condition | threshold |
|---|---|
| no accepted board fix | 5 s |
| off the path | 0.8 m |
| no route progress reported | 1 s |
| any other minimum risk manoeuvre | a node or topic the stack needs has failed |

Nothing checks for a car that is engaged but blocked or crawling; the person with the
transmitter is that check.

## Step 6: Run Analysis

Open the bag in PlotJuggler, on the car's desktop or another computer with AutoSDV:

```bash
just tool plotjuggler
```

| plot | topic |
|---|---|
| target speed | `/control/command/control_cmd/longitudinal/velocity` |
| measured speed | `/vehicle/status/velocity_status/longitudinal_velocity` |
| motor PWM (`data[1]` is the steering) | `/autosdv/actuator_node/debug/pwm_values/data[0]` |
| distance from the path | `/planning/waypoint_path_publisher/progress/distance_to_path` |
| the EKF's pose | `/localization/kinematic_state` |
| the board fixes | `/localization/pose_estimator/pose_with_covariance` |

For the path, click the `x` field, Ctrl-click the `y` field, and drag the pair with the
**right** mouse button for an XY plot; *1:1* keeps the axes at one scale. Read in this
order:

1. **Distance from the path.** A peak in or after the U-turn is normal; a steady offset on
   a straight points at the steering centre or the survey.
2. **The board fixes against the EKF's pose.** A jump as a new board comes into view
   means that board, or the one before, is surveyed wrong.
3. **Measured against target speed.** Repeating spikes and dips are the ESC's dead band
   ([Tutorial 9](09-drive-the-vehicle.md)).

!!! tip "A bag is a directory"
    Offered the `.db3` file alone, PlotJuggler answers "No plugin can handle that"; open
    the `metadata.yaml` beside it. If the plots stay black on a remote desktop, start it
    with `ros2 run plotjuggler plotjuggler --disable_opengl`.

## Another Path Tracker

The tracker is a plug-in. The default is
`autosdv_waypoint_follower.pure_pursuit:PurePursuit`, with its lookahead and cornering
settings in the package's `config/path_tracker.param.yaml`. Put your own class in its
place on the command line, on the bench first:

```bash
just waypoint bench route_dir:=$PWD/routes/uturn tracker_class:=my_pkg.my_tracker:MyTracker
```

`tracker_api.py` in the package describes the class it expects.

## Remote Access

Log in over the car's Wi-Fi hotspot as in [Tutorial 8](08-bring-up-sensors.md#step-1-power-on-with-the-powertrain-off)
(attach a monitor once to read the hotspot's name and password in *Settings → Wi-Fi*).
The laptop has no internet while on the hotspot; move files with `scp`:

```bash
scp -r <user>@10.42.0.1:~/AutoSDV/rosbags/waypoint_uturn_1 .
```

Watch RViz and the plots over **RDP** at the same address. If RDP does not stay
connected, **VNC** starts a second desktop:

```bash
./setup.sh --run --only turbovnc-virtualgl turbovnc-xstartup   # once per car
/opt/TurboVNC/bin/vncpasswd                                    # once
vncserver :2              # a desktop at 10.42.0.1:5902; vncserver -kill :2 to stop
```

Start RViz there with `vglrun -d :1 rviz2`.

## Troubleshooting

| symptom | cause, or remedy |
|---|---|
| the survey refuses: fewer than two boards, or the origin never seen | drive closer and slower; check the origin ID and the `dictionary` |
| `survey_report.yaml` flags a board | another pass past it from a different angle; check it is flat and not leaning over 10° |
| every distance in the map slightly wrong | `marker_size` is not the measured black square: `just aruco-map solve DIR marker_size:=X` |
| the preflight fails *fixes* | no board in view from the start box: the car is not in the box, or not pointing along the route |
| the preflight fails *start* | the car is not in the box, or `just waypoint reinit` is needed after putting it back |
| the stack refuses the route folder, or drives past the boards' real places | the route was not combined with the survey (Step 2) |
| the car stops mid-route with an emergency stop | no board for 5 s, or more than 0.8 m off the path: add a board where the trail ran on odometry, and survey again |
| the car does not move after engage | a battery at its swap mark; the transmitter in manual; a controller that faulted three times |
| the car lurches, coasts, lurches at low speed | the ESC dead band: `esc_deadzone_compensation: true` and a measured `drive_floor_pwm` |
| a parameter edit has no effect | the stack was not restarted, or you edited another copy than the one the car runs |
| the car swings wide or cuts inside in the U-turn | the steering calibration or the tracker's lookahead, not the speed controller |
| the `ssh` connection dropped during a run | switch to manual with the transmitter, log in again, `tmux attach` |
| `ssh` cannot reach the car | the laptop is not on the car's hotspot, or is on a second network as well |
| the RViz window is black | close it; it reopens |

## Results

A hall map made from one drive past printed boards, a car that localizes on it, and an
autonomous run with its bag. The survey serves any route taped from the same start box.
For a larger space, or one without boards, [Tutorial 11](11-build-the-map.md) builds a
LiDAR map instead.
