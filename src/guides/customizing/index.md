# Customizing AutoSDV

Where to change AutoSDV for a project of your own, and how to turn an idea into a result
someone else can reproduce. These pages assume you have worked through the
[Tutorial](../../tutorial/00-what-you-will-build.md).

| page | answers |
|---|---|
| [Setting Resolution](settings.md) | which file a parameter comes from, and how to change it |
| [Engage and Drive Debugging](debugging.md) | why the car will not engage or drive |
| [Extending Perception and Localization](extending.md) | where your own detector, model or pose estimator plugs in |
| [Planning Recipes for Small Lanes](planning-recipes.md) | tested planning values for 1 m lanes |

## Customizable Parts

| location | what it is | may you edit it? |
|---|---|---|
| `/opt/autoware/1.5.0/` | official Autoware 1.5.0, installed from Debian packages | **no**: root-owned, and it must stay a clean upstream baseline |
| `src/` (not a submodule) | AutoSDV's own packages: launch files, parameter files, maps, tools | yes, in your fork |
| `src/...` submodules | drivers, forks of Autoware packages, per-car parameters | yes, but push in lockstep (below) |
| `data/`, `play_log/`, `tmp/`, `build/`, `install/` | data, logs and build output | data yes; the rest is generated |

Every AutoSDV change to Autoware's behaviour lives under `src/`: launch and parameter files
in [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch),
[a fork of `autoware_launch`](settings.md#the-autoware_launch-fork), and patched packages
as submodules. A bug you reproduce against `/opt/autoware/1.5.0` is an upstream bug.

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

Before changing anything, run `just sim planning map_path:=MAP_DIR`, set the initial pose
and a goal in RViz, and run `just tool preflight` in a second terminal. Every step should
PASS once the car drives; if not, see [Debugging](debugging.md).

**Open every terminal for the stack by `cd`-ing into the clone.** direnv also selects
the DDS middleware, and terminals with different middleware cannot see each other's
topics.

### Submodule Push Order

Push a submodule before its pin ([Version Control](../version-control.md#submodule-commits)).
The submodules point at `NEWSLabNTU` repositories you cannot push to, so fork the one you
change and point your fork of AutoSDV at it:

```bash
git submodule set-url src/param/autoware_individual_params https://github.com/<you>/autoware_individual_params.git
git -C src/param/autoware_individual_params remote set-url origin https://github.com/<you>/autoware_individual_params.git

# 1. commit and push inside the submodule, on a branch (never on a detached HEAD)
cd src/param/autoware_individual_params
git switch -c my-project
git commit -am "my_car: ..."
git push -u origin my-project
cd -

# 2. only then record the new pin (and the new URL) in the superproject
git add .gitmodules src/param/autoware_individual_params
git commit -m "Point individual_params at our fork; my_car: ..."
git push
```

Before committing a pin, check for a `+`, which marks a submodule whose checkout differs
from its pin:

```bash
git submodule status --recursive | grep '^+'
```

Most project work needs no submodule change: launch and parameter files are in-tree under
[`src/launcher/`]([[ autosdv_src ]]/src/launcher). The exceptions are the seven
[RC planning files](settings.md#rc-planning-files), in [`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a),
and the per-car values, in [`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d).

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

With `--symlink-install`, edits to YAML, XML and Python files apply on the next launch;
a *new* file needs a rebuild of its package.

## Project Planning

### Project Types

| kind | example | hook in the repository |
|---|---|---|
| evaluate an existing method | compare localization methods, or the CPU and CUDA point-cloud pipelines, on the same recorded laps | `pose_source:=cuda_ndt\|ndt\|mcl`, `localization_preset:=default\|eagleye\|indoor`, `pointcloud_backend:=cpu\|cuda`, `localization_pointcloud_backend:=cpu\|cuda`; replay with `just map replay` |
| a new method | a planner tuning for 1 m lanes, a new pose estimator, a controller gain schedule | the [setting layers](settings.md#setting-layers); [Planning Recipes](planning-recipes.md); `pose_source_package`; your own package |
| integrate a sensor or a model | a camera detector whose objects reach planning; a new sensor | the [perception plug-in points](extending.md); `sensor_suite`, `camera_model`, `lidar_model`; TensorRT engines |

For an evaluation, record bags once and replay the same bags under each configuration.
Set MCL's seed (`mcl_random_seed:=1`), or two runs of the same bag differ.

### Measurement

| question | tool |
|---|---|
| how good is the pose, and how do runs compare? | `just map replay my_car MAP_DIR BAG` ends with a localization report; other scripts: [Localization Diagnostics](../localization-diagnostics.md). `compare_ndt_runs.py` needs `/localization/pose_estimator/pose` in the bags, which `just map`'s topic lists omit |
| what did it cost on the Jetson? | `scripts/profiling/jetson_gpu_sampler.py -o tmp/gpu.csv`; [`scripts/profiling/host_resource_sampler.py`]([[ autosdv_src ]]/scripts/profiling/host_resource_sampler.py); [`scripts/profiling/README.md`]([[ autosdv_src ]]/scripts/profiling/README.md) |
| what did the car do? | a bag of the run: `just map record --vehicle-id my_car --kind run --map MAP_DIR`; its topic list is [`src/map/autosdv_map_tools/config/record/run_topics.txt`]([[ autosdv_src ]]/src/map/autosdv_map_tools/config/record/run_topics.txt) |

**Write down the commit hash and the exact command line of every measured run.**

### Project Plan Contents

- **The question**, and the quantity that answers it.
- **The baseline**: today's commit and launch arguments, measured like your change.
- **The hook** you change; a change to Autoware's own code needs a plan for carrying it in
  your fork.
- **The data**: bags, maps and runs, how many, under what conditions.
- **The metric and its tool**, chosen before you see results.
- **The compute cost** on a Jetson Orin already running the stack, and how you measure it.
- **The fallback** if the idea does not work.

### Autoware Upgrades

`develop` stays on Autoware 1.5.0. An opt-in Autoware 2.1.0 port on the branch
`feature/autoware-2.1.0`, verified on a workstation only, never on a car, installs beside
1.5.0 and builds into its own trees (`build-2.1.0/`, `install-2.1.0/`); its setup is in
the branch's documentation. It offers:

- **Diffusion Planner**, a learned trajectory generator (Zheng et al., ICLR 2025,
  arXiv:2501.15564), trained on full-size cars on public roads, far from 1 m lanes.
  **Safety:** with it, the rule-based planning pipeline (velocity smoother and obstacle
  stop included) is not launched, so nothing enforces AutoSDV's overall speed limit.
  Set a speed cap of your own and check it in simulation before any car run.
- **Direction change** (reversing at lanelet cusps) for three-point turns; passes in the
  planning and RC simulators, untested on a car.
- A generator/selector planning framework that takes your own trajectory generator.

Learned perception models such as BEVFusion, TransFusion, StreamPETR and FRNet already
ship with 1.5.0.
