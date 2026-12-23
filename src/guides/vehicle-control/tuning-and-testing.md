# Tuning & Testing

The tools that test the vehicle interface, what to plot, and what to check when the car
does not respond. For the procedures, from the first PWM measurement to a tuned speed
controller, follow
[Vehicle Actuation and Speed Control](../../tutorial/09-drive-the-vehicle.md).

## Test Tools

!!! danger "Tools that drive the motor"

    Run only one program that drives the motor at a time, and stop `just launch` before
    using a tool marked "directly". A second person must hold the transmitter.

| Tool | Drives the motor | Does |
|---|---|---|
| `just control basic vehicle_id:=car_b` | on command | starts the vehicle interface and the ZED camera's IMU, without Autoware |
| `just tool controller` | on command | a keyboard window that publishes speed, tire angle and gear |
| `just control straight` | yes | replays about 10 m straight at 0.8 m/s, then stops |
| `just control circle` | yes | replays about one circle at 0.6 m/s with a 15° tire angle, then stops |
| [`scripts/control/keyboard_pwm_control.py`]([[ autosdv_src ]]/scripts/control/keyboard_pwm_control.py) | directly | sets raw motor and steering PWM from the keyboard, without ROS |
| [`scripts/testing/speed_control/run_trial.sh`]([[ autosdv_src ]]/scripts/testing/speed_control/run_trial.sh) | directly | runs a guarded speed step test and records it |
| `just waypoint steer-hold` | yes | holds the steering at a fixed offset while the car drives slowly |
| `just waypoint steer-fit` | no | computes the steering ratio from measured circles |
| `just calibration vehicle car_b` | on command | starts the vehicle stack without a planner, for the speed steps |
| `just calibration speed-steps` | after `just waypoint engage` | commands speed steps (0, 0.3, 0.6, 0 m/s) through the normal command path |
| `just calibration record` | no | records what the motor fit reads, to `rosbags/calibration_<time>` |
| `just calibration fit-motor` | no | fits the motor's dead band, gain and time constant to that recording |
| [`scripts/testing/speed_control/hall_edges.py`]([[ autosdv_src ]]/scripts/testing/speed_control/hall_edges.py) | no | counts the hall sensor's edges and measures their widths |
| [`scripts/control/gpio_read.py`]([[ autosdv_src ]]/scripts/control/gpio_read.py) | no | shows the hall sensor pin's level and edges live |
| [`scripts/control/gpio_speed.py`]([[ autosdv_src ]]/scripts/control/gpio_speed.py) | no | shows the wheel speed without ROS |
| `just tool plotjuggler` | no | starts PlotJuggler for live topics and CSV files |
| `just tool preflight` | no | checks a running stack and names what stops it from engaging or moving |
| `just tool tui` | on command | a terminal monitor that shows pose and speed, sets routes, and engages |

### Vehicle Interface Alone

`just control basic` loads the same parameter files as the full stack, including the car's
`speed_controller.param.yaml`. It has no `vehicle_cmd_gate` and no planning, so the
[speed limit](./overview.md#speed-limits) does not apply.

### Keyboard Window

`just tool controller` needs a display. Click the window to focus it.

| Key | Does |
|---|---|
| Up, Down | target speed by 0.1 m/s, at most 1.0 m/s |
| Left, Right | tire angle by 1°, at most 22.5° |
| Enter | steering centred |
| Space | target speed 0 |
| `x`, `c`, `v` | gear DRIVE, REVERSE, PARK |
| `z` | gate mode AUTO or EXTERNAL |

The steps and limits are in [`src/vehicle/control_test/config/keyboard_control.yaml`]([[ autosdv_src ]]/src/vehicle/control_test/config/keyboard_control.yaml). The
target speed **stays set when you release the key**: press Space to stop. The window has two
output presets:

| Preset | Publishes to | Use with |
|---|---|---|
| External (Standard), the default | `/external/selected/control_cmd` and `gear_cmd` | the full stack; press `z` for EXTERNAL |
| Direct (Bypass) | `/control/command/control_cmd` and `gear_cmd` | `just control basic` |

### Trajectory Replay

`just control straight` and `just control circle` publish a timed profile from
[`src/vehicle/control_test/trajectories/`]([[ autosdv_src ]]/src/vehicle/control_test/trajectories). Start `just control basic` first. The replay has
no distance, overspeed or stall guard, and the profile's own speeds are the only limit. It
prints the mean squared speed error at the end.

### Raw PWM Keyboard

`keyboard_pwm_control.py --vehicle-id car_b` reads the car's neutral, limits and centre from
its `actuator.param.yaml`. Options such as `--stop`, `--motor-max` and `--centre` override
them for one run, and `--motor-step` sets the count per key press. It applies none of the
actuator's safety stops.

### Speed Step Test

`run_trial.sh <vehicle_id> <name>` runs `velocity_report` and the actuator alone, publishes
a speed profile, and aborts on overspeed, stall, distance, a lost speed report or run time.
It writes `tmp/speed_control/<vehicle_id>/<name>.csv` and prints the steady error, standard
deviation, rise time and peak of each step.

- Arguments before `--` are actuator parameters, for example `-p kp_speed:=8.0`.
- Arguments after `--` go to `step_test.py`, for example `--profile 0:1,0.3:2,0:2`.
- `-p dry_run:=true` writes no PWM.

The guards and their defaults are in
[Step Test](../../tutorial/09-drive-the-vehicle.md#step-test).

## Plot Topics

| Plot | Topic |
|---|---|
| target speed | `/control/command/control_cmd/longitudinal/velocity` |
| measured speed | `/vehicle/status/velocity_status/longitudinal_velocity` |
| commanded tire angle | `/control/command/control_cmd/lateral/steering_tire_angle` |
| motor and steering PWM | `/autosdv/actuator_node/debug/pwm_values/data[0]`, `data[1]` |
| P, I and D terms | `/autosdv/actuator_node/debug/pid_values/data[4]`, `data[5]`, `data[6]` |

`mode` and `esc_state`, next to `pwm_values`, are text: read them with `ros2 topic echo`. To
turn a curve into a parameter change, see
[Response Curves](../../tutorial/09-drive-the-vehicle.md#response-curves).

To record the same signals:

```bash
ros2 bag record -o tmp/control_test \
  /control/command/control_cmd /vehicle/status/velocity_status \
  /autosdv/actuator_node/debug/pwm_values /autosdv/actuator_node/debug/pid_values \
  /autosdv/actuator_node/debug/mode /autosdv/actuator_node/debug/esc_state
```

## Troubleshooting

Start with the actuator's mode, which says why the motor gets the PWM it gets:

```bash
ros2 topic echo --qos-durability transient_local /autosdv/actuator_node/debug/mode
```

### Motor Without Response

| Observation | Cause or remedy |
|---|---|
| The actuator exits at start | read its message: it names a missing `vehicle_id` or the refused parameter |
| The log says `Failed to initialize PCA9685` | check the board with `sudo i2cdetect -y 7`, the `i2c` group, and the [wiring](../../reference/hardware/wiring-diagrams.md#pca9685-pwm-driver) |
| Mode `waiting` | no control command or no speed report has arrived yet |
| Mode `override_neutral:command_timeout` | the command source stopped, or its stamps are stale; the log says which |
| Mode `override_neutral:emergency` | Autoware asked for the stop; see [Minimum Risk Manoeuvre](../mrm.md) |
| Mode `override_neutral:wheel_speed` | the motor was driven with no wheel speed; check the sensor, below |
| Mode `active`, PWM changes, no motion | the selector switch is on the transmitter, the drive battery is off, or the PWM is below `forward_start_pwm` |
| Full stack: the car does not engage | `just tool preflight` |

### Zero Wheel Speed

1. Push the car on the floor, not on a stand, and watch the module's LED. If it stays off,
   check the 5 V supply and the gap to the magnets.
2. If the LED flashes, run `hall_edges.py`. If it counts nothing, the signal does not reach
   pin 16.
3. If it counts about 36 rising edges per metre, check that `velocity_report_node` runs and
   that `pin` in `velocity_report.yaml` matches.

Stop the vehicle interface before running `hall_edges.py`, `gpio_read.py` or
`gpio_speed.py`: only one program can hold the pin.

### Speed Oscillation

| Observation | Cause or remedy |
|---|---|
| Lurch, coast, lurch, at low speed | the ESC dead band; see [ESC Dead-Band Compensation](./control-details.md#esc-dead-band-compensation) |
| Steady swing around the target | lower `kp_speed` or `ki_speed` |
| Spikes in the measured speed only | a loose sensor or uneven magnet spacing |

### Steering Faults

| Observation | Cause or remedy |
|---|---|
| Left turns the car right | the sign of `tire_angle_to_steer_ratio` |
| Any command goes to full lock | the default ratio is loaded; [measure the car's](../../tutorial/09-drive-the-vehicle.md#step-3-steering-calibration) |
| Small commands do nothing | the servo's dead band; set `steer_deadband` |
| The car pulls to one side | `init_steer` is off centre |
| Jitter, or no response to PWM changes | the servo's 6 V supply from the ESC, or a binding linkage |

## Related

- [Control Details](./control-details.md): every parameter and debug topic
- [Hardware](./hardware.md): the measured values of each car
- [Command Reference](../../reference/commands.md): all recipes
