# AutoSDV Architecture

AutoSDV is Autoware, the open-source autonomous driving stack, fitted to a 1:10 car.
Three ideas explain almost everything else in this book: the software comes in
**layers**, the driving system is Autoware's **pipeline** of components, and one
**launch file** assembles that pipeline for one particular car.

## Software Layers

![The four software layers of an AutoSDV machine](../figures/diagrams/layers.webp)

Only the top layer is built on your machine. Autoware arrives as prebuilt Debian
packages in `/opt/autoware/1.5.0`, so there is no Autoware source tree to compile;
AutoSDV's own packages (the launch files, the sensor kit, the vehicle interface, the
per-car settings) are a colcon workspace you build with `just build`. A terminal must
know about all four layers before anything runs: [Environment Setup](environment.md)
shows how, and what each missing layer looks like.

## Autoware Pipeline

![The Autoware pipeline as AutoSDV runs it](../figures/diagrams/pipeline.webp)

Each box is an Autoware **component**, a group of nodes under one topic namespace
(`/sensing`, `/localization`, `/perception`, `/planning`, `/control`, `/vehicle`).
Data flows left to right: the car senses, works out where it is, sees what is around
it, plans a trajectory, and turns it into motor and steering commands. Two loops close
it: the **map** feeds localization, perception and planning, and the **vehicle
interface** reports the measured speed and steering back.

What is AutoSDV's own sits at the two ends. Sensing is AutoSDV's sensor kit (the
drivers for its LiDARs and the ZED camera, and where they are mounted); the vehicle
interface is AutoSDV's PWM driver for the ESC and the steering servo. Between them run
Autoware's own components, with settings for a small car.
[Autoware Pipeline and Topic Names](autoware-conventions.md) reads topic names, frames and message
types off this picture.

## Launch Entry Point

![What just launch starts: the include tree of autosdv.launch.yaml](../figures/diagrams/launch-tree.webp)

`just launch vehicle_id:=car_b` runs `autosdv.launch.yaml` with `play_launch`. It
first loads the car's own preset from `individual_params`, so the same command picks
the right sensors on every car; then the perception and localization presets; then one
include per component. Every default along the way can be overridden on the command
line (`pose_source:=ndt`, `localization_preset:=indoor`, `launch_perception:=false`).
[Launch Files](launch-files.md) follows an argument through this tree, and
[Setting Resolution](../guides/customizing/settings.md) shows where a
setting can come from.

## Further Reading

| you want to | read |
|---|---|
| learn the system step by step, in simulation first and then on the car | the [Tutorial](../tutorial/00-what-you-will-build.md) |
| look up a launch argument, a sensor, a localization method, a parameter | the [User Manual](../running/on-the-vehicle.md) |
| see what is running and why something is silent | [Runtime Inspection](inspecting.md) |
| change AutoSDV for a project of your own | the [Developer Guide](../guides/customizing/index.md) |
| learn ROS 2 itself: nodes, topics, QoS, launch syntax | the official [ROS 2 Humble tutorials](https://docs.ros.org/en/humble/Tutorials.html), then [Tutorial 7](../tutorial/07-ros2-instrumenting-a-drive.md) |
