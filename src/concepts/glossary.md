# Glossary

Terms as this book uses them.

## Software and Environment

**Workspace**: a directory whose `src/` holds ROS 2 packages, built by colcon into
`build/` and `install/`, such as AutoSDV's repository root.

**Package**: the unit ROS 2 installs and finds things by; a launch file is
addressed as `<package> <file>`.

**Overlay / underlay**: each `source …/setup.bash` adds an overlay over the
environments already sourced, its underlay. AutoSDV overlays Autoware, which
overlays ROS 2 ([Environment Setup](./environment.md)).

**colcon**: the build tool, wrapped by `just build`.

**rosdep**: installs the system and ROS dependencies packages declare, so
AutoSDV has no per-driver `apt install` steps.

**direnv**: sources the environment from `.envrc` when you enter the directory;
a convenience over the two `source` lines.

## Launch

**Launch file**: a YAML, XML or Python file that starts nodes with parameters and
remappings, and includes other launch files.

**Launch argument**: a launch file's input, `name:=value`; always a string, and
gone once the launch file is evaluated.

**Parameter**: a named value of a running node, read with `ros2 param get`.

**Substitution**: a value computed during launch evaluation: `$(var x)`,
`$(find-pkg-share pkg)`, `$(env NAME default)`, `$(eval "...")`.

**Preset**: a launch file of argument defaults only, selected by name (perception
and localization).

**Composable node**: a node loaded into a shared process, so messages pass
in-process.

**Component container**: the process hosting composable nodes; killing a launcher
by PID instead of process group leaves them as orphans.

**`play_launch`**: AutoSDV's own launch runner, a drop-in for `ros2 launch` with
process-group shutdown, a web UI and monitoring
([when to fall back](../tutorial/06-play-launch.md)).

## Messaging

**Node**: a process (or composable node) in the ROS graph.

**Topic**: a named channel; publishers write, subscribers read.

**QoS**: Quality of Service, the per-endpoint policy that decides whether a
publisher and subscriber connect; a `RELIABLE` subscriber gets nothing from a
`BEST_EFFORT` publisher ([Runtime Inspection](./inspecting.md)).

**TF**: the tree of coordinate frames; `/tf` carries changing transforms,
`/tf_static` fixed ones.

**rosbag**: a recording of topic traffic, replayed with `ros2 bag play`, plus
`--clock` when the stack runs on simulated time.

## Vehicle State

**Pose**: position and orientation, usually the vehicle's in the `map` frame.

**Twist**: linear and angular velocity, estimated separately from pose;
`localization_preset` selects its source.

**Odometry**: motion integrated from wheel rotation and IMU; smooth and locally
accurate, but drifts without bound.

**`base_link`**: the vehicle body frame, at the centre of the rear axle; sensor
frames are relative to it.

## Localization

**NDT**: Normal Distributions Transform; matches a 3-D scan against a point cloud
map held as a grid of Gaussians. AutoSDV's default is `cuda_ndt` (GPU), with `ndt`
(CPU) as fallback.

**MCL**: Monte Carlo Localization; a particle filter matching a 2-D `LaserScan`
against an occupancy grid.

**PCD**: Point Cloud Data, the file format of NDT's 3-D map.

**Occupancy grid**: MCL's 2-D map of free, occupied and unknown cells: a `.pgm`
image plus a `.yaml` with its resolution and origin.

**lanelet2**: the road-network map format (lanes, stop lines, traffic rules),
used by planning and by perception for filtering; stored as `lanelet2_map.osm`.

**NVTL**: Nearest Voxel Transformation Likelihood, NDT's score for how well a scan
matched the map; low means poor.

**TP**: Transformation Probability, NDT's other match score.

**Convergence gate**: the NVTL threshold below which the matcher discards a scan
as not converged, as it also does for a frame that hits `max_iterations`; no pose
is published for it.

**GLIM**: the LiDAR-inertial SLAM package that builds the point cloud map, keeping
an editable dump (factor graph, submaps, trajectories), not just a cloud.

**Loop closure**: recognising a revisited place and correcting the drift
accumulated in between; a mapping concern, made hard by a restricted field of
view.

## Sensing and Perception

**Deskew**: correcting a scan for the vehicle's motion during the sweep; needs a
per-point time offset, which not every LiDAR driver provides.

**Ring**: one constant-elevation scan line of a spinning LiDAR, extracted to make
a 2-D `LaserScan` from a 3-D sensor.

**Voxel grid**: downsampling by keeping one point per cell of a 3-D grid.

**CenterPoint**: the LiDAR 3-D object detection model AutoSDV runs.

**TensorRT**: NVIDIA's inference runtime; it compiles an `.onnx` model into an
`.engine` tied to the TensorRT version and the GPU, so engines cannot be shipped
prebuilt.

**`cuda_blackboard`**: how CUDA pipeline stages pass GPU pointers; process-local,
so all CUDA stages must share one container.

## Operation

**MRM**: Minimum Risk Manoeuvre, how the system stops safely.

**Comfortable stop**: the gentler MRM, a controlled deceleration, against the
emergency stop's hardest braking.

**Diagnostic graph**: the tree of health checks Autoware aggregates into one
verdict, which decides when an MRM is needed.

**ODD**: Operational Design Domain, the conditions a system is designed for.

**Planning simulator**: a kinematic vehicle model and no sensors; exercises
planning and control.

**Logging simulation**: recorded sensor data replayed through the real stack;
exercises localization and perception too.

**Mapless mode**: indoor operation with no map and no localization.
