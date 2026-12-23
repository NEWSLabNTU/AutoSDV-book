# Development Guide

## Code Development

- **[Source Code Walkthrough](./source-code.md)**: the repository's structure
- **[Version Control](./version-control.md)**: the superproject and its submodules

## System Configuration

- **[Presets](./presets.md)**: `perception_preset` and `localization_preset`
- **[Localization Methods](./localization-methods.md)**: the `pose_source` options
- **[Maps](./maps.md)**: the map each method needs, built and validated
- **[The CUDA Point Cloud Pipeline](./sensor-integration/lidar.md#preprocessing-chain)**: GPU preprocessing

## Sensors and Vehicle

- **[Sensor Integration](./sensor-integration/using-sensors.md)**: the sensors,
  their drivers and configuration
- **[Vehicle Control](./vehicle-control/overview.md)**: the control system, its
  hardware and tuning

## Working Habits

**Read configuration out of git, not out of a submodule working tree.** A
working tree can be ahead of, behind, or unrelated to the commit the
superproject pins, so a conclusion drawn from it may be about code no one else
has. **Push a submodule before its pin**; see
[Version Control](./version-control.md#submodule-commits).
