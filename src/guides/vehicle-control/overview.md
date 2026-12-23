# Vehicle Control Overview

The vehicle interface turns Autoware's control command into motor and steering PWM,
and reports the car's speed, steering, gear and mode back to Autoware. It lives in
[`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a), in three packages:

| Package | Holds |
|---|---|
| `autosdv_vehicle_description` | the vehicle model and its geometry, `config/vehicle_info.param.yaml` |
| `autosdv_vehicle_launch` | `launch/vehicle_interface.launch.xml`, which starts the nodes below |
| `autosdv_vehicle_interface` | the nodes and their parameters, `params/*.yaml` |

To calibrate, drive and tune a car step by step, follow
[Vehicle Actuation and Speed Control](../../tutorial/09-drive-the-vehicle.md).

## Command Path

![How a command reaches the wheels: control_cmd to actuator_node, over I2C to the PCA9685, channel 0 to the ESC and motor, channel 1 to the steering servo; the KY-003 hall sensor feeds velocity_report_node, whose speed goes to the actuator and Autoware; steering_status_node echoes the command](../../figures/diagrams/command-path.webp)

1. Planning publishes a trajectory.
2. Autoware's trajectory follower turns it into a target speed and a tire angle.
3. `vehicle_cmd_gate` selects the command source, applies its limits, and publishes
   `/control/command/control_cmd`.
4. `actuator_node` converts the command to two PWM counts, 100 times a second, and
   writes them to the PCA9685.

The actuator uses the command's velocity and tire angle only. It ignores the
acceleration field.

## Nodes

All nodes run in the `/autosdv` namespace.

| Node | Rate | Does | Parameters |
|---|---|---|---|
| `actuator_node` | 100 Hz | speed control, steering conversion, safety stops, PWM output | `actuator.yaml`, `vehicle_info.param.yaml`, the car's files |
| `velocity_report_node` | 20 Hz | wheel speed from the hall sensor | `velocity_report.yaml` |
| `steering_status_node` | 30 Hz | republishes the commanded tire angle | `steering_status.yaml`, `vehicle_info.param.yaml` |
| `gear_manager_node` | 30 Hz | gear status, inferred from the motor PWM and the speed | `gear_manager.yaml`, `actuator.yaml`, the car's `actuator.param.yaml` |
| `control_mode_manager_node` | 10 Hz | control mode status and the mode service | `control_mode_manager.yaml` |
| `signal_manager_node` | 10 Hz | turn indicator and hazard light status (simulated: the car has no lamps) | `signal_manager.yaml` |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/control/command/control_cmd` | `autoware_control_msgs/msg/Control` | in |
| `/control/command/gear_cmd` | `autoware_vehicle_msgs/msg/GearCommand` | in |
| `/control/command/turn_indicators_cmd` | `autoware_vehicle_msgs/msg/TurnIndicatorsCommand` | in |
| `/control/command/hazard_lights_cmd` | `autoware_vehicle_msgs/msg/HazardLightsCommand` | in |
| `/control/command/emergency_cmd` | `tier4_vehicle_msgs/msg/VehicleEmergencyStamped` | in |
| `/system/fail_safe/mrm_state` | `autoware_adapi_v1_msgs/msg/MrmState` | in |
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | out, and in to the actuator |
| `/vehicle/status/steering_status` | `autoware_vehicle_msgs/msg/SteeringReport` | out |
| `/vehicle/status/gear_status` | `autoware_vehicle_msgs/msg/GearReport` | out |
| `/vehicle/status/control_mode` | `autoware_vehicle_msgs/msg/ControlModeReport` | out |
| `/vehicle/status/turn_indicators_status` | `autoware_vehicle_msgs/msg/TurnIndicatorsReport` | out |
| `/vehicle/status/hazard_lights_status` | `autoware_vehicle_msgs/msg/HazardLightsReport` | out |

The actuator's debug topics are in [Control Details](./control-details.md#debug-topics).

## Launch

The interface starts with the full stack. `launch_vehicle:=false` leaves it out:

```bash
just launch vehicle_id:=car_b launch_vehicle:=false
```

To start it alone:

```bash
source install/setup.bash
play_launch launch autosdv_vehicle_launch vehicle_interface.launch.xml vehicle_id:=car_b
```

Arguments of `vehicle_interface.launch.xml`. `just launch` forwards only `vehicle_id`,
so the others apply to a direct launch or to a launch file that passes them on.

| Argument | Default | Meaning |
|---|---|---|
| `vehicle_id` | none, required | the physical car: `car_a`, `car_b`, `car_c` |
| `hardware` | `real` | `sim` replaces the PCA9685 and the hall sensor with the RC simulator |
| `is_simulation` | `false` | `true` computes the PWM but writes nothing |
| `speed_controller_class` | `autosdv_vehicle_interface.speed_controller:AckermannSpeedPID` | the [speed controller plug-in](./control-details.md#speed-controller-plug-in) |
| `speed_controller_params` | empty | the plug-in's parameters, as a YAML mapping in a string |
| `speed_controller_dt_source` | `velocity_report` | the time step the controller receives: `velocity_report` or `loop` |
| `emergency_stop_on_any_mrm` | `false` | `true` brakes on every MRM, comfortable stop included |
| `actuator_param_overrides` | `actuator.yaml` | a parameter file loaded after `actuator.yaml` and before the car's files |
| `actuator_log_level` | `info` | log level of the actuator |

## Per-Car Files

What differs between physical cars lives in
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>/`:

| File | Holds |
|---|---|
| `autosdv_vehicle/actuator.param.yaml` | the ESC's PWM points, the servo's centre, ends, ratio and dead band |
| `autosdv_vehicle/speed_controller.param.yaml` | the car's speed controller tuning; empty until the car is tuned |
| `autosdv.preset.yaml` | launch defaults: sensor kit, vehicle model, sensor suite, GNSS |
| `autosdv_sensor_kit/` | sensor calibration and IMU bias |

The actuator loads `actuator.yaml`, `vehicle_info.param.yaml`, `actuator_param_overrides`,
the car's `actuator.param.yaml`, then its `speed_controller.param.yaml`. The last file
wins.

`car_a`, `car_b` and `car_c` are physical cars. `sim` and `twin` are simulated ones.
The actuator refuses to start without a `vehicle_id`, because the cars stop at different
PWM counts and the wrong value drives a car instead of stopping it.

## Control Modes

`control_mode_manager_node` infers the mode it reports on `/vehicle/status/control_mode`:

| Mode | Value | Reported when |
|---|---|---|
| `NOT_READY` | 6 | during the first 3 s (`startup_delay`), or before any control command has arrived |
| `AUTONOMOUS` | 1 | a control command arrived within the last 2 s (`command_timeout`) |
| `MANUAL` | 4 | manual mode was requested through the service |
| `DISENGAGED` | 5 | commands stopped arriving |

The service takes `AUTONOMOUS` (1) or `MANUAL` (4):

```bash
ros2 service call /control/control_mode_request \
  autoware_vehicle_msgs/srv/ControlModeCommand "{mode: 4}"
```

The mode is a status for Autoware. **The actuator does not read it**, so requesting
`MANUAL` does not stop the motor. Neither does the mode follow the
[selector switch](../../reference/hardware/wiring-diagrams.md#signals-and-data) that
gives the wheels to the transmitter.

## Safety Stops

A safety stop always wins over the speed controller. It applies `brake_pwm` while the
car moves faster than `brake_threshold` (0.2 m/s), for at most 1.5 s
(`override_brake_duration`), then holds neutral.

| Cause | Condition | Parameter in `actuator.yaml` |
|---|---|---|
| No control command | none usable for 0.3 s; the steering is centred too | `control_cmd_timeout` |
| Stale control command | the stamp is more than 0.5 s from the node's clock, so the command is dropped | `control_cmd_max_stamp_age` |
| No speed report | none for 0.5 s | `velocity_timeout` |
| No wheel motion | the motor is driven 10 counts above `forward_start_pwm` for 1 s while the speed reads below 0.05 m/s | `wheel_speed_check_*` |
| Emergency from Autoware | `emergency_cmd` from `vehicle_cmd_gate`, or an emergency-stop or failed MRM | `enable_emergency_input` |
| Controller fault | the plug-in raised an exception or returned a value that is not a number | `controller_fault_holdoff`, `controller_max_faults` |

- Each stop clears when its cause does, except two. The wheel motion stop holds until the
  command has been a stop for 1 s. The controller stays disabled after three faults,
  until the node restarts.
- The wheel motion check needs the car's `forward_start_pwm`. Car B allows 3 s.
- On a normal exit the actuator writes neutral and centres the steering. **It cannot do so
  after `kill -9` or a crash of the computer**: the PCA9685 keeps sending its last pulse.
  Keep the transmitter in reach, and see the
  [selector switch](../../reference/hardware/wiring-diagrams.md#signals-and-data).

Autoware's own stop mechanisms are in [Minimum Risk Manoeuvre](../mrm.md).

## Speed Limits

`autosdv_speed_limit` limits what the planner asks for: 3 km/h as shipped, 10 km/h at
most (`max_speed_kmh` in [`src/planning/autosdv_speed_limit/config/`]([[ autosdv_src ]]/src/planning/autosdv_speed_limit/config)). It acts on planning,
so a tool that publishes `/control/command/control_cmd` directly bypasses it.
`vehicle_cmd_gate` runs with Autoware's limits (25 m/s), which do not constrain a car of
this size; they are in
[`src/launcher/autosdv_launch/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml). The actuator clamps the tire angle to `max_steer_angle`, 0.349 rad.

## Steering Feedback

!!! warning "`steering_status` is the command, not a measurement"

    **The vehicle has no steering angle sensor.** `steering_status_node` takes the
    commanded tire angle, clamps it to `max_steer_angle`, applies a first-order lag of
    0.1 s (`steering_response_time`) and publishes the result. Nothing observes the
    wheels.

Consequences:

- **The lateral controller has no feedback.** Autoware's MPC reads this topic as the
  current steering, so servo lag, dead band, saturation and linkage play are invisible to
  it. A gain that looks stable in the controller's own state may not be stable on the car.
- **It reads 0 in any bag recorded while disengaged**, because there is no command to
  echo. A manually driven recording cannot validate the steering geometry.

To compare the two:

```bash
ros2 topic echo /control/command/control_cmd --field lateral.steering_tire_angle
ros2 topic echo /vehicle/status/steering_status --field steering_tire_angle
```

The tire angle can be estimated from the yaw rate and the speed, but this is not wired in.
The measurements and limits are in
[`steering-status-has-no-feedback.md`]([[ autosdv_src ]]/docs/reports/steering-status-has-no-feedback.md).

## Related

- [Hardware](./hardware.md): the PWM board, the ESC, the servo and the speed sensor
- [Control Details](./control-details.md): algorithms and parameters
- [Tuning & Testing](./tuning-and-testing.md): test tools and troubleshooting
