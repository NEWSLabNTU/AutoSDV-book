# Command Reference

Every `just` recipe of the AutoSDV repository. Run them from the repository root.

```bash
just              # every recipe, modules expanded
just bag          # one module's recipes
just bag play     # a module's recipe; `just bag::play` is the same
```

Most recipes source the environment and wrap one command. The recipes are in [`justfile`]([[ autosdv_src ]]/justfile),
`just/*.just` and [`demo/justfile`]([[ autosdv_src ]]/demo/justfile). Arguments written `KEY:=VALUE` go to the launch file.
How to add a module is explained by the comments at the top of `justfile`.

| Module | Covers |
|--------|--------|
| [`arbiter`](#arbiter-rc-override-firmware) | firmware of the RC override arbiter board |
| [`aruco-map`](#aruco-map-marker-maps) | surveying ArUco boards into a map |
| [`bag`](#bag-recording-and-playback) | rosbag recording, playback and mapping |
| [`calibration`](#calibration-field-calibration) | speed steps, motor fit, braking and detector reports |
| [`control`](#control-control-system-testing) | control test launch and canned trajectories |
| [`coss`](#coss-coss-park-scenario) | the COSS Park recording and its two simulations |
| [`demo`](#demo-end-to-end-scenarios) | end-to-end replay, reports, localization benchmarks |
| [`map`](#map-map-construction-and-validation) | mapping drives, point cloud, lanelet and grid maps, replay against a map |
| [`sim`](#sim-simulation) | the planning simulator and the RC car simulator |
| [`tool`](#tool-development-and-monitoring) | RViz, PlotJuggler, drive monitor, manual control |
| [`twin`](#twin-isaac-sim-digital-twin) | car A's digital twin in Isaac Sim |
| [`waypoint`](#waypoint-waypoint-follower) | following a route with ArUco localization |

## Root Recipes

| Recipe | Does |
|--------|------|
| `just build` | build every package in `src/` |
| `just test` | run the tests and print the results |
| `just clean` | delete `build/`, `install/` and `log/`, after a prompt |
| `just launch "ARGS"` | launch the full system; `vehicle_id:=<car>` is required |
| `just checkout` | set every submodule to its recorded commit, moving those that differ |
| `just setup` | run [`./setup.sh`]([[ autosdv_src ]]/setup.sh), the interactive installer |
| `just setup-autoware-data` | mirror Autoware's model tree into `data/autoware_data`, which is writable |
| `just engines` | fetch TensorRT engines published for this board, else build them |
| `just build-engines` | build the TensorRT engines here |
| `just export-engines` | package this board's engines for a release |

### `just build`

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release --cargo-args --release
```

Before that, the recipe checks the Python environment, selects a CUDA toolkit that the
driver can run and that knows the GPU (`CUDA_HOME` overrides the choice), and clears the
builds of packages configured with another one.

To build one package by hand, keep all these flags and add `--packages-select <package>`.
Without `--cargo-args --release`, the CUDA NDT matcher is built unoptimized and takes about
80 ms per scan instead of 5.

### `just launch`

```bash
just launch vehicle_id:=car_b
just launch "vehicle_id:=car_b use_gnss:=true"
```

See [On the Vehicle](../running/on-the-vehicle.md#launch-arguments) for the command it runs
and all its arguments.

### TensorRT Engines

A perception node compiles its ONNX model into a TensorRT engine the first time it starts,
which takes minutes per model. The engine recipes do this ahead of the first launch.

`just build-engines` builds five models: CenterPoint tiny, the YOLOX camera detector, and
three traffic light models. `just engines`, which the setup program runs, first looks for
a published set that matches this board.

- Engines are specific to the GPU and the TensorRT version. Run the recipe on the target
  board, and again after an Autoware or JetPack upgrade.
- Autoware saves an engine beside its model. If that directory is not writable, every
  launch compiles again.
- On amd64, Autoware discards engines built with another patch version of TensorRT than
  its own. `just build-engines` compares the versions and warns; the `tensorrt-runtime`
  setup step installs the matching one.

## `arbiter`: RC Override Firmware

Needs PlatformIO (`./setup.sh --run --only platformio`).

| Recipe | Does |
|--------|------|
| `just arbiter test` | host unit tests, no board needed |
| `just arbiter build` | cross-compile for the XIAO RP2350 |
| `just arbiter flash` | flash over USB. The first time, hold BOOT while plugging the board in |
| `just arbiter monitor` | USB serial log, one line per mode change |
| `just arbiter clean` | remove the build output |

A second build of the same logic, on Zephyr with nano-ros, has the recipes `nros-setup`
(about 1 GB, once), `nros-build`, `nros-flash`, `nros-clean`, `nros-sim` (Wokwi) and
`nros-qemu`.

## `aruco-map`: Marker Maps

Surveys ArUco boards with the car's ZED. Nothing here drives the car.

| Recipe | Does |
|--------|------|
| `just aruco-map survey ORIGIN_ID [DIR] [--align]` | drive past every board by hand; Ctrl-C solves the map, in board `ORIGIN_ID`'s frame |
| `just aruco-map scan ORIGIN_ID [DIR]` | the survey without `--align` |
| `just aruco-map save` | solve and write the running scan without stopping it |
| `just aruco-map align [DIR]` | optional: put the map in the start box's frame |
| `just aruco-map solve [DIR] [--origin ID]` | solve a recorded scan again, without a car |
| `just aruco-map check [DIR]` | drive by hand and watch the localization |

`DIR` is a new `surveys/<date>_<time>` for a survey, and `surveys/latest` for the others.
Pass `vehicle_id:=<car>` for the car's calibration.

## `bag`: Recording and Playback

| Recipe | Does |
|--------|------|
| `just bag record` | record the topics of [`scripts/rosbag/outdoor_topics.txt`]([[ autosdv_src ]]/scripts/rosbag/outdoor_topics.txt) to `rosbags/outdoor_<date>_<time>` |
| `just bag record-proof [OUT]` | record a run with the topic list the digital twin also records |
| `just bag play` | play the newest `rosbags/outdoor_*`, with `--clock` |
| `just bag map VEHICLE_ID [BAG] [ARGS]` | build a point cloud map with GLIM, from the newest recording unless `BAG` is given |

What a recording contains is in
[Datasets and Rosbags](../running/datasets.md#your-recordings). `bag map` works for cars
with a VLP-16 or a Robin-W, and writes `<BAG>_glim/raw_map.pcd`.

## `calibration`: Field Calibration

Measures the car's motor and braking with a scripted drive that has no planner. Three
terminals, in this order: `vehicle`, `record`, `speed-steps`. The car starts when you run
`just waypoint engage`.

| Recipe | Does |
|--------|------|
| `just calibration vehicle VEHICLE_ID [KEY:=VALUE ...]` | the vehicle stack without a planner, localized on ArUco boards |
| `just calibration record [NAME]` | record what the reports below read, with the actuator's parameters, to `rosbags/calibration_<time>` |
| `just calibration speed-steps [STEPS] [HOLD] [MAX_DISTANCE]` | **drives the car** through target speeds once engaged; by default 0, 0.3, 0.6, 0 m/s, 4 s each, at most 2.5 m |
| `just calibration fit-motor BAG [-o FILE]` | fit the motor model to a speed-step recording |
| `just calibration braking-report BAG` | reaction time and deceleration of each stop |
| `just calibration detector-report BAG LIDAR` | detection rate and time of the reflective board detector (`vlp16` or `robin-w`) |

## `control`: Control System Testing

| Recipe | Does |
|--------|------|
| `just control basic vehicle_id:=car_b` | the vehicle interface alone, with the car's tuning |
| `just control straight` | about 10 m straight at 0.8 m/s, then a stop |
| `just control circle` | about one circle to the left, 15 degrees of steering at 0.6 m/s, then a stop |

Start `basic` first. The two trajectories are sent straight to the vehicle interface: no
planner and no speed limit applies to them. Lift the wheels for a first try. See
[Tuning and Testing](../guides/vehicle-control/tuning-and-testing.md).

## `coss`: COSS Park Scenario

| Recipe | Does |
|--------|------|
| `just coss planning-sim` | `just sim planning` on the COSS map |
| `just coss logging-sim [cpu\|gpu]` | the stack fed from the recording |
| `just coss play-rosbag [RATE]` | play the recording into a running `logging-sim`, from a second terminal |
| `just coss download-rosbag` | fetch the recording |
| `just coss demo` | the same as `just demo run` |

`logging-sim cpu`, the default, passes `pose_source:=ndt launch_perception:=false`; `gpu`
passes `pose_source:=cuda_ndt` and runs perception. Each launch recipe prints the
`play_launch` command it runs. See
[Planning Simulation](../tutorial/02-planning-simulation.md) and
[Logging Simulation](../tutorial/03-logging-simulation.md).

## `demo`: End-to-End Scenarios

What the run, its variants and its reports do is in
[COSS Park Scenario](../running/coss-park-scenario.md).

| Recipe | Does |
|--------|------|
| `just demo check` | check the rosbag, map, build, `play_launch` and CUDA toolkit; exits non-zero if something is missing |
| `just demo fetch-data` | download the rosbag if it is missing |
| `just demo prepare` | `fetch-data`, then `just build` |
| `just demo run [LABEL]` | the COSS replay, end to end |
| `just demo run-headless`, `run-manual-init`, `run-raw-speed` | its variants |
| `just demo stop` | stop the stack a run left up |
| `just demo list-runs`, `clean` | list or delete the recorded runs |
| `just demo report`, `yaw-bias`, `map-quality [RUN_DIR]` | reports on a run, by default the newest |
| `just demo compare a=DIR b=DIR` | runs side by side |
| `just demo bench`, `bench-offline`, `bench-nvtl-probe`, `bench-report` | matcher benchmarks |
| `just demo exhibition VEHICLE_ID [MODEL]` | live perception on a car, without map, localization, planning or control |

`exhibition` shows the detections in RViz. `MODEL` is `centerpoint` by default;
`centerpoint_tiny` needs less of the GPU.

## `map`: Map Construction and Validation

From a mapping drive to a map directory, in order. `BAG` and `MAP_DIR` are directories.

| Recipe | Does |
|--------|------|
| `just map stack VEHICLE_ID` | the car's sensors alone, for a mapping drive with the transmitter |
| `just map record --vehicle-id VEHICLE_ID` | record the drive to `rosbags/map_<date>_<time>`, and check it on Ctrl-C |
| `just map check-bag BAG` | check again whether GLIM can use a recording |
| `just map glim BAG [--cpu] [--keep-dump]` | build the point cloud with GLIM, to `BAG_glim/raw_map.pcd` |
| `just map downsample CLOUD MAP_DIR --voxel V` | reduce the cloud to one point per `V` metres, as `MAP_DIR/pointcloud_map.pcd` |
| `just map check-lanelet MAP_DIR` | check that the lanelet2 map is a closed loop with speed limits |
| `just map lanelet-speed MAP_DIR` | list the speed limits; `--all`, `--corners`, `--straights KMH` or `--lanelet ID=KMH` set them |
| `just map replay VEHICLE_ID MAP_DIR BAG [KEY:=VALUE ...]` | replay a recording against the map, with a localization report |
| `just map check MAP_DIR [POSE_SOURCE]` | check that a map directory is usable, by default for `cuda_ndt` |
| `just map grid-from-pcd MAP_DIR [--z-min A --z-max B]` | build an occupancy grid from a height band of the point cloud map |
| `just map grid-from-bag BAG MAP_DIR` | build one from a recorded drive |

- `record --kind run --map MAP_DIR` records a drive on a map instead, with the localization,
  planning and control topics.
- `check-lanelet` takes `--direction cw|ccw` and `--start-boundary [MIN,MAX]` to require more.
- `check` also verifies that the grid and the lanelet2 map are in the same frame. Without
  the z limits, `grid-from-pcd` prints the height distribution and a suggested band. Further
  flags: `--resolution`, `--min-points` (PCD) and `--min-hits` (bag).

See [Maps](../guides/maps.md) for what each step needs and writes.

## `sim`: Simulation

| Recipe | Does |
|--------|------|
| `just sim planning [map_path:=DIR] [KEY:=VALUE ...]` | the planning simulator: no sensors, localization, GPU or rosbag. COSS Park unless `map_path` is given |
| `just sim rc [KEY:=VALUE ...]` | the RC car simulator: Autoware's planning with the real vehicle interface and a model of the car |
| `just sim fit-coastdown CSV` | refit the simulator's rolling resistance and drag from a coast-down |
| `just sim coss-park` | the logging simulation, the rosbag and a localization recording, started by fixed delays. Needs GNU `parallel`; prefer `just demo run` |

Arguments of `just sim rc`:

| Argument | Default | Meaning |
|---|---|---|
| `map` or `track` | a straight | a map directory |
| `variant` | `nominal` | the vehicle model variant |
| `rviz` | `true` with a display | start RViz |
| `enable_object_recognition` | `false` | `true` passes dummy objects placed in RViz on to planning |

The others are in [RC Simulator](../guides/rc-simulator.md#launch-arguments).

### Deprecated Names

They still work, and print the new name.

| Deprecated | Use |
|------------|-----|
| `just sim logging` | `just coss logging-sim` |
| `just bag download` | `just coss download-rosbag` |

## `tool`: Development and Monitoring

| Recipe | Does |
|--------|------|
| `just tool rviz` | RViz with AutoSDV's layout |
| `just tool plotjuggler` | plot topics against time, live or from a bag |
| `just tool tui` | the drive monitor: state, pose, speed and NDT statistics in a terminal |
| `just tool preflight [--window N]` | why the car does not engage or move: read-only checks, in the order to fix them |
| `just tool controller` | keyboard manual control, in a window (needs a display) |
| `just tool zed` | the ZED node alone |

**`tui`** also drives the system from the keyboard: it sets the initial pose and the route
from named poses, engages, stops and limits the speed, so it works over SSH without RViz.
The poses are in [`scripts/testing/drive/poses.json`]([[ autosdv_src ]]/scripts/testing/drive/poses.json) and are those of COSS Park.

**`controller`** moves the car without the planner. Its speed and steering limits are in
[`src/vehicle/control_test/config/keyboard_control.yaml`]([[ autosdv_src ]]/src/vehicle/control_test/config/keyboard_control.yaml) (1 m/s as shipped).

## `twin`: Isaac Sim Digital Twin

Car A in Isaac Sim 6.1, driven by AutoSDV's Autoware. Needs Isaac Sim (`ISAAC_ROOT`) and a
checkout of scenario-world-bridge (`SWB_ROOT`). The guide is [`docs/guides/isaac-twin.md`]([[ autosdv_src ]]/docs/guides/isaac-twin.md) in
the AutoSDV repository.

| Recipe | Does |
|--------|------|
| `just twin world [STEP]` | build the COSS world, from a given step on |
| `just twin up [ROUTE] [WORLD]` | start the simulator and Autoware, on ROS domain 47 |
| `just twin drive [ROUTE]` | localize, set the goal, engage and wait for arrival |
| `just twin record [NAME]` | record the run, with the topics of `just bag record-proof` |
| `just twin down` | stop what `up` started |
| `just twin generate`, `check` | write the files generated from the vehicle's specification, or check that they are current |
| `just twin vehicle-check` | test the simulated car alone on a flat plane |

## `waypoint`: Waypoint Follower

Follows a route with a path tracker (pure pursuit by default) and ArUco localization,
instead of Autoware's planner. A route is a directory with `route.yaml`, `path.csv` and
its marker map; `route:=NAME` or `route_dir:=DIR` selects one.

| Recipe | Does |
|--------|------|
| `just waypoint stack VEHICLE_ID [KEY:=VALUE ...]` | the stack on a car, with the route `hall_demo` by default |
| `just waypoint bench [KEY:=VALUE ...]` | the same stack on a workstation, with a model of the car |
| `just waypoint preflight` | checks before engaging |
| `just waypoint engage`, `disengage` | start and stop driving |
| `just waypoint restart-run` | start a new run from where the car is |
| `just waypoint reinit` | localize again, with the car back in the start box |
| `just waypoint health` | rates, CPU, memory, GPU and temperatures of the running stack |
| `just waypoint camera-check [ROUTE_DIR] [SECONDS]` | quality of the marker fixes, in the start box |
| `just waypoint loc-check [DIR]` | drive the route by hand and watch the localization |
| `just waypoint make-uturn RADIUS`, `make-straight LENGTH` | generate a route; a dry run without `--write` |
| `just waypoint route-map [DIR]` | regenerate a route's marker map from its `route.yaml` |
| `just waypoint steer-hold OFFSET`, `steer-fit OFFSET:RADIUS ...` | measure the steering ratio. `steer-hold` **drives the car** in a circle |
