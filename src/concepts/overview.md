# AutoSDV Architecture

AutoSDV is Autoware, the open-source autonomous driving stack, fitted to a 1:10 car.
Three ideas explain most of this book: the software comes in **layers**, the driving
system is Autoware's **pipeline** of components, and one **launch file** assembles
that pipeline for a particular car.

## Software Layers

![The four software layers of an AutoSDV machine](../figures/diagrams/layers.webp)

Only the top layer is built on your machine: Autoware arrives as prebuilt Debian
packages in `/opt/autoware/1.5.0`, while AutoSDV's own packages (launch files, sensor
kit, vehicle interface, per-car settings) are a colcon workspace built with
`just build`. [Environment Setup](environment.md) shows how a terminal finds all four
layers.

## Autoware Pipeline

![The Autoware pipeline as AutoSDV runs it](../figures/diagrams/pipeline.webp)

Each box is an Autoware **component**, a group of nodes under one topic namespace
(`/sensing`, `/localization`, `/perception`, `/planning`, `/control`, `/vehicle`).
Data flows left to right, from sensors to motor and steering commands. The **map**
feeds localization, perception and planning, and the **vehicle interface** reports
measured speed and steering back.

AutoSDV's own code sits at the two ends: the sensor kit (drivers for its LiDARs and
ZED camera, and their mounting) and the vehicle interface (a PWM driver for the ESC
and steering servo). Between them run Autoware's components, with settings for a small
car. [Autoware Pipeline and Topic Names](autoware-conventions.md) reads topic names,
frames and message types off this picture.

## Launch Entry Point

![What just launch starts: the include tree of autosdv.launch.yaml](../figures/diagrams/launch-tree.webp)

`just launch vehicle_id:=my_car` runs `autosdv.launch.yaml`, which loads the car's
preset (so each car gets its own sensors), then the perception and localization
presets, then one include per component; the command line overrides any default.
[Launch Files](launch-files.md) walks this tree, and
[Setting Resolution](../guides/customizing/settings.md) shows where a setting can come
from.

## Further Reading

New to ROS 2? Start with the
[ROS 2 Humble tutorials](https://docs.ros.org/en/humble/Tutorials.html), then
[Tutorial 7](../tutorial/07-ros2-instrumenting-a-drive.md). To learn AutoSDV step by
step, follow the [Tutorial](../tutorial/00-what-you-will-build.md).
