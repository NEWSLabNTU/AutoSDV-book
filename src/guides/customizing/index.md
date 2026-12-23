# Customizing AutoSDV

How to change AutoSDV for a project of your own: which parts of the stack are yours to
edit, how the launch files assemble it, where every setting comes from, how to debug a
car that will not drive, where new perception and localization plug in, and how to turn
an idea into a result someone else can reproduce.

These pages do not solve a particular problem; they show where the levers are, and assume
you have worked through the [Tutorial](../../tutorial/00-what-you-will-build.md).

| page | answers |
|---|---|
| [Setting Resolution](settings.md) | the launch tree, the layers a parameter arrives through, which file wins, proving what a node loaded, editing a parameter file |
| [Engage and Drive Debugging](debugging.md) | simulator, bag, then car; the tools; the "won't engage" ladder; symptom tables |
| [Extending Perception and Localization](extending.md) | the three perception plug-in points, the ZED detector with your own YOLO model, your own node, your own pose estimator |
| [Planning Recipes for Small Lanes](planning-recipes.md) | speed layers, U-turns, road-side parking and obstacle avoidance in 1 m lanes, with tested parameter values |

## Customizable Parts

| location | what it is | may you edit it? |
|---|---|---|
| `/opt/autoware/1.5.0/` | official Autoware 1.5.0, installed from Debian packages | **no**: root-owned, and it must stay a clean upstream baseline |
| `src/` (not a submodule) | AutoSDV's own packages: launch files, parameter files, maps, tools | yes, in your fork |
| `src/...` submodules | drivers, forks of Autoware packages, per-car parameters | yes, but push in lockstep (below) |
| `data/`, `play_log/`, `tmp/`, `build/`, `install/` | data, logs and build output | data yes; the rest is generated |

Every AutoSDV change to Autoware's behaviour lives under `src/`. Launch and parameter files
are in [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch),
[a fork of `autoware_launch`](settings.md#the-autoware_launch-fork) with the same layout;
patched packages are submodules. A bug you reproduce against
`/opt/autoware/1.5.0` is therefore an upstream bug, and worth reporting upstream.

## Fork Workflow

Work in a fork of AutoSDV, on a branch from `develop`:

```bash
cd ~/AutoSDV                 # enter the clone so direnv loads its environment
git fetch https://github.com/NEWSLabNTU/AutoSDV.git develop
git switch -c my-project FETCH_HEAD
git submodule update --init --recursive
just build
direnv reload
git push -u origin my-project
```

Then make one simulator run before changing anything: start the planning simulator on
your map (`just sim planning map_path:=MAP_DIR`), set the initial pose and a goal in RViz,
and in a second terminal run
`just tool preflight`. Every step should PASS once the car is driving; if one does not,
[Debugging](debugging.md) says where to look.

**Open every terminal for the stack by `cd`-ing into the clone.** direnv also selects
the DDS middleware, and two terminals with different middleware cannot see each other's
topics.

### Submodule Push Order

The superproject records each submodule as a commit hash. A hash that exists only on
your laptop is a pin nobody else (including the car) can check out. The submodules
point at `NEWSLabNTU` repositories you cannot push to, so fork the one you change and
point your fork of AutoSDV at it:

```bash
git submodule set-url src/param/autoware_individual_params https://github.com/<you>/autoware_individual_params.git
git -C src/param/autoware_individual_params remote set-url origin https://github.com/<you>/autoware_individual_params.git

# 1. commit and push inside the submodule, on a branch (never on a detached HEAD)
cd src/param/autoware_individual_params
git switch -c my-project
git commit -am "car_b: ..."
git push -u origin my-project
cd -

# 2. only then record the new pin (and the new URL) in the superproject
git add .gitmodules src/param/autoware_individual_params
git commit -m "Point individual_params at our fork; car_b: ..."
git push
```

Before committing a pin, check that nothing is uncommitted underneath; a `+` means a
submodule's checkout differs from its recorded pin:

```bash
git submodule status --recursive | grep '^+'
```

Most project work needs no submodule change: launch files and Autoware's parameter files
are in-tree under [`src/launcher/`]([[ autosdv_src ]]/src/launcher). The exceptions are the seven
[RC planning files](settings.md#rc-planning-files), in [`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a),
and the per-car values, in [`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d). More on submodules: [Version Control](../version-control.md).

### Custom Packages

Put it under `src/` and build just that package with the flags `just build` uses:

```bash
mkdir -p src/project && cd src/project
ros2 pkg create --build-type ament_python my_pkg
cd ../..
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select my_pkg
direnv reload
```

With `--symlink-install`, later edits to YAML, XML and Python files apply on the next
launch without a rebuild. A *new* file still needs a rebuild of its package: the symlink
into `install/` does not exist yet.

## Project Planning

### Project Types

| kind | example | hook in the repository |
|---|---|---|
| evaluate an existing method | compare localization methods, or the CPU and CUDA point-cloud pipelines, on the same recorded laps | `pose_source:=cuda_ndt\|ndt\|mcl`, `localization_preset:=default\|eagleye\|indoor`, `pointcloud_backend:=cpu\|cuda`, `localization_pointcloud_backend:=cpu\|cuda`; replay with `just map replay` |
| a new method | a planner tuning for 1 m lanes, a new pose estimator, a controller gain schedule | the [setting layers](settings.md#setting-layers); [Planning Recipes](planning-recipes.md); `pose_source_package`; your own package |
| integrate a sensor or a model | a camera detector whose objects reach planning; a new sensor | the [perception plug-in points](extending.md); `sensor_suite`, `camera_model`, `lidar_model`; TensorRT engines |

For an evaluation, fix the input: record bags once, then replay the same bags under each
configuration. MCL is not deterministic unless you set its seed (`mcl_random_seed:=1`);
without it two runs of the same bag differ.

### Measurement

| question | tool |
|---|---|
| how good is the pose on a replay? | `just map replay car_b MAP_DIR BAG` ends with a localization report; live: `python3 scripts/testing/localization/ndt_quality_report.py --seconds 120` |
| which NDT signal moved first when it failed? | `python3 scripts/testing/localization/ndt_timeseries.py --seconds 300 -o tmp/ndt` |
| how do several runs compare? | `python3 scripts/testing/localization/compare_ndt_runs.py a=<bag_dir> b=<bag_dir>`; the bags must contain `/localization/pose_estimator/pose`, which the topic lists of `just map` do not include |
| what did it cost on the Jetson? | `scripts/profiling/jetson_gpu_sampler.py -o tmp/gpu.csv`; [`scripts/profiling/host_resource_sampler.py`]([[ autosdv_src ]]/scripts/profiling/host_resource_sampler.py); [`scripts/profiling/README.md`]([[ autosdv_src ]]/scripts/profiling/README.md) |
| what did the car do? | a bag of the run: `just map record --vehicle-id car_b --kind run --map MAP_DIR`; its topic list is [`src/map/autosdv_map_tools/config/record/run_topics.txt`]([[ autosdv_src ]]/src/map/autosdv_map_tools/config/record/run_topics.txt) |

**Write down the commit hash and the exact command line of every measured run.** A
result you cannot reproduce from those two is not a result.

### Project Plan Contents

- **The question**, in one sentence, with the quantity that answers it.
- **The baseline**: the stack as it is today (commit, launch arguments), measured the
  same way as your change.
- **The hook**: which file, launch argument or plug-in point you change, and why that
  one. A plan that changes Autoware's own code needs a plan for how the change is carried
  in your fork.
- **The data**: which bags, maps and runs, how many, recorded under what conditions.
- **The metric and its tool**, decided before you look at the results.
- **The compute budget**: the car is a Jetson Orin that already runs the whole stack;
  say what your addition costs and how you will measure it.
- **The fallback**: what you will report if the main idea does not work.

### Autoware Upgrades

`develop` stays on Autoware 1.5.0. An opt-in port to Autoware 2.1.0 lives on the branch
`feature/autoware-2.1.0`, verified on a workstation only, never on a car. It installs
beside 1.5.0 and builds into its own trees (`build-2.1.0/`, `install-2.1.0/`); the
branch's own documentation has the setup. What it offers a project:

- **Diffusion Planner**, a learned trajectory generator (Zheng et al., ICLR 2025,
  arXiv:2501.15564). Its models were trained on full-size cars on public roads, so 1 m
  lanes are far outside their training data. **Safety:** with it, the rule-based planning
  pipeline (velocity smoother and obstacle stop included) is not launched, so nothing
  listens to AutoSDV's overall speed limit. Establish a speed cap of your own and check it
  in simulation before any car run.
- **Direction change** (reversing at cusps in the lanelet), which makes three-point
  turns possible; it passes in the planning and RC simulators, untested on a car.
- A generator/selector planning framework into which your own trajectory generator can
  be plugged.

Many learned perception models (BEVFusion, TransFusion, StreamPETR, FRNet, among others)
are already installed with 1.5.0: evaluating one of them does not need 2.1.0.
