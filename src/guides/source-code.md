# Source Code Walkthrough

The AutoSDV follows the [superproject](https://en.wikibooks.org/wiki/Git/Submodules_and_Superprojects) convention. It sorts its packages by function into directories, and keeps the drivers and the packages shared with other projects as Git submodules. It is built atop Autoware plus additional packages specific to the project and constitutes a large ROS workspace.

Here you can visit the GitHub repository:

[https://github.com/NEWSLabNTU/AutoSDV](https://github.com/NEWSLabNTU/AutoSDV).


| Directory       | Function                                                                       |
|-----------------|--------------------------------------------------------------------------------|
| `AutoSDV/`      |                                                                                |
| `├── data/`     | Data files used or loaded at runtime.                                          |
| `├── docker/`   | Docker container build scripts.                                                |
| `├── scripts/`  | Auxiliary scripts for setup, rosbag management, and utilities.                 |
| `├── just/`     | The recipe groups (`just map`, `just bag`, `just sim` and others).             |
| `├── setup/`    | The setup program and its installation scripts.                                |
| `├── src/`      | The source code packages.                                                      |
| `├── justfile`  | Task runner recipes for build, launch, test, and other common commands.        |
| `├── setup.sh`  | Starts the setup program.                                                      |
| `└── README.md` | The introductory document to get the first impression of the project.          |


## Source Package Categories

| Directory               | Function                                                |
|-------------------------|---------------------------------------------------------|
| `AutoSDV/src/`          | The entry to the Autoware source tree.                  |
| `├── calibration/`      | Calibration tools and utilities.                        |
| `├── launcher/`         | Launch files and settings of the whole driving system.  |
| `├── localization/`     | Localization packages (NDT, CUDA NDT, MCL, ArUco).      |
| `├── map/`              | Mapping, point cloud and lanelet tools (`just map`).    |
| `├── param/`            | Values of each car: calibration, PWM points, defaults.  |
| `├── perception/`       | Perception packages.                                    |
| `├── planning/`         | Speed limit, waypoint follower and other planners.      |
| `├── sensing/`          | CUDA point cloud filters.                               |
| `├── sensor_component/` | Sensor drivers and sensing data processors.             |
| `├── sensor_kit/`       | Sensor related parameters and launch files.             |
| `├── simulation/`       | RC simulator, vehicle bench, car A's digital twin.      |
| `├── system/`           | System runtime and monitoring components.               |
| `└── vehicle/`          | Vehicle interface, field calibration and control tests. |


## Vehicle Interface Packages

`AutoSDV/src/vehicle/autosdv_vehicle_launch/`

| Directory                          | Function                                      |
|------------------------------------|-----------------------------------------------|
| `.../autosdv_vehicle_launch/`      |                                               |
| `├── autosdv_vehicle_interface/`   | Powertrain control and its state measurement. |
| `├── autosdv_vehicle_description/` | Dimensions, mesh files, small-car planning values. |
| `└── autosdv_vehicle_launch/`      | Launch files to start the vehicle interface.  |


## Per-Car Parameter Package

[`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d) holds the values that differ from car to car, one
folder for each `vehicle_id`:

`AutoSDV/src/param/autoware_individual_params/individual_params/config/`

| Directory                    | Function                                                          |
|------------------------------|-------------------------------------------------------------------|
| `├── car_a/`, `car_b/`, `car_c/` | The physical cars.                                             |
| `│   ├── autosdv.preset.yaml` | The car's default sensor suite and models.                        |
| `│   ├── autosdv_sensor_kit/` | Sensor positions and IMU bias.                                    |
| `│   └── autosdv_vehicle/`    | PWM points, steering ratio and speed-controller tuning.           |
| `├── sim/`                   | The simulated car.                                                |
| `├── twin/`                  | Car A's digital twin.                                             |
| `└── default/`               | Templates, and the values for Autoware's sample sensor kits.      |


## Sensor Related Packages

| Directory                                     | Function                             |
|-----------------------------------------------|--------------------------------------|
| `AutoSDV/src/`                                |                                      |
| `├── sensor_component/`                       | Sensor drivers and preprocessors.    |
| `└── sensor_kit/`                             |                                      |
| `    └── autosdv_sensor_kit_launch/`          |                                      |
| `        ├── autosdv_sensor_kit_description/` | Coordinates of each sensor.          |
| `        └── autosdv_sensor_kit_launch/`      | Additional launch files for sensors. |
