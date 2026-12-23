# Control Details

The algorithms and parameters of the vehicle interface. It converts a target speed and a
tire angle to PWM; following the trajectory is the job of Autoware's trajectory follower.

Defaults are in
[`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_interface/params/actuator.yaml`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/blob/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_interface/params/actuator.yaml). A
car's own files override them; see [Per-Car Files](./overview.md#per-car-files).

## Longitudinal Control

### Modes

At every tick (100 Hz) the actuator picks one mode, from the top of this table down. With
$v^*$ the target speed and $v$ the measured speed:

| Mode | Condition | Motor PWM |
|---|---|---|
| `override_brake` | a [safety stop](./overview.md#safety-stops), still moving | `brake_pwm` |
| `override_neutral` | a safety stop, stopped or past the brake time | `init_pwm` |
| `waiting` | no command or no speed report yet | `init_pwm` |
| `brake` | $v^*$ near zero, $v$ above `brake_threshold` | `brake_pwm` |
| `full_stop` | $v^*$ and $v$ near zero | `init_pwm` |
| `coast` | $v^*$ near zero, $v$ between the two thresholds | `init_pwm` |
| `deadband_hold` | speed error below `velocity_deadband` | the last PWM |
| `active` | otherwise | the speed controller's output, clamped to `min_pwm` and `max_pwm` |

"Near zero" is below `full_stop_threshold`. The speed controller runs only in `active`, so
its integral cannot drive the car on a stop command.

| Parameter | Default | Meaning |
|---|---|---|
| `rate` | 100.0 Hz | control loop rate |
| `full_stop_threshold` | 0.1 m/s | a speed below this counts as zero |
| `brake_threshold` | 0.2 m/s | a zero target brakes above this speed |
| `velocity_deadband` | 0.0 m/s | the default turns `deadband_hold` off |
| `min_pwm`, `max_pwm` | 360, 470 | motor clamp |
| `init_pwm`, `brake_pwm` | 370, 340 | neutral and brake; [set per car](./hardware.md#motor-esc) |

The parameters of the safety stops:

| Parameter | Default |
|---|---|
| `control_cmd_timeout` | 0.3 s |
| `control_cmd_max_stamp_age` | 0.5 s (0 turns it off) |
| `velocity_timeout` | 0.5 s (0 turns it off) |
| `override_brake_duration` | 1.5 s |
| `enable_emergency_input` | `true` |
| `wheel_speed_check_enabled` | `true` |
| `wheel_speed_check_pwm_margin` | 10 counts above `forward_start_pwm` |
| `wheel_speed_check_time` | 1.0 s |
| `wheel_speed_check_min_speed` | 0.05 m/s |
| `controller_fault_holdoff` | 1.0 s |
| `controller_max_faults` | 3 |
| `neutral_write_timeout` | 0.5 s |

`wheel_speed_check_enabled` is the only one that also takes effect while the node runs.

### Speed Controller

The default controller, `AckermannSpeedPID`, is a PID around neutral. With
$e = v^* - v$, neutral $n$ = `init_pwm`, and $m$ half the clamp's range (55 counts):

$$
\mathrm{PWM} = n + \mathrm{clip}_{\pm m}\left(K_p e + K_i \int e\,dt - K_d \dot v\right)
$$

- $v$ passes a low-pass filter first (factor 0.3, fixed in the code).
- The derivative acts on the measured speed, not on the error, and is low-pass filtered.
- The integral is limited to `integral_limit`, and stops while the output is saturated.
- The output is at most $n$ + 55, so it does not reach `max_pwm`. The plug-in parameter
  `max_pwm_offset` raises that limit.
- There is no feed-forward: without the compensation below, the integral carries the command
  from neutral through the ESC's dead band.
- A safety stop resets the controller.

| Parameter | Default | Meaning |
|---|---|---|
| `kp_speed` | 12.0 | proportional gain, counts per m/s |
| `ki_speed` | 10.0 | integral gain |
| `kd_speed` | 0.001 | derivative gain |
| `integral_limit` | 50.0 | largest integral term, in counts |
| `enable_conditional_integration` | `true` | stop integrating while saturated |
| `derivative_filter_alpha` | 0.15 | low-pass factor of the derivative; lower is smoother |
| `esc_deadzone_compensation` | `false` | see below |
| `drive_floor_pwm` | 0 | lowest PWM while moving; 0 means `forward_hold_pwm` + 1 |

Car C sets `ki_speed` 6.0, `esc_deadzone_compensation` `true` and `drive_floor_pwm` 397.
Cars A and B run the defaults.

**Time step.** With `speed_controller_dt_source` at its default, `velocity_report`, the
controller receives the time since the last speed report instead of the loop period. Speed
reports arrive at 20 Hz and the loop runs at 100 Hz, so the integral grows about three times
faster than `ki_speed` suggests. `loop` passes the loop period.

### ESC Dead-Band Compensation

Between `forward_hold_pwm` and `forward_start_pwm` a stopped car stays stopped and a
moving car keeps moving. A PID that crosses this band lurches, backs off, coasts, and
repeats. `esc_deadzone_compensation` avoids the cycle for a positive target:

- From rest, the command starts at `forward_start_pwm`.
- Once moving, the PID works upward from `drive_floor_pwm` and never goes below it.

It needs both thresholds measured, and `drive_floor_pwm` strictly between them. Otherwise
the actuator refuses to start.

### ESC State and Reverse

The actuator tracks the [ESC's state](./hardware.md#motor-esc) from the commands it
sends, and publishes it on `/autosdv/actuator_node/debug/esc_state`: `locked`,
`forward`, `arming`, `armed`, or `unmodelled` when the car's thresholds are not set.

- It starts as `armed`, because an earlier manual test may have left the ESC so. The first
  forward drive clears it.
- While `armed`, a command below `reverse_stop_pwm` is replaced by neutral unless the target
  speed is negative.
- It never runs the arming sequence, so the stack does not drive backward on purpose.

At startup it refuses a car file in which:

- `brake_pwm` or `min_pwm` is at or below `reverse_arm_pwm`.
- `init_pwm` is not between `reverse_stop_pwm` and `forward_start_pwm` - 1.
- `forward_hold_pwm` is not between `init_pwm` and `forward_start_pwm` - 1.
- `reverse_start_pwm` is not below `reverse_stop_pwm`.

A threshold of 0 means not measured, and skips its checks.

### Speed Controller Plug-In

`speed_controller_class` names a Python class as `package.module:Class`. The class needs:

| Method | Called |
|---|---|
| `__init__(params)` | once, with the PWM points, the gains and `speed_controller_params` |
| `update(target_speed, measured_speed, dt)` | every tick in `active`; returns a PWM count |
| `reset()` | after every safety stop |

The actuator clamps the output and applies every safety stop around it. It refuses to start
when the class cannot be loaded. `speed_controller_params` reaches the vehicle interface
from `just sim rc` and the waypoint follower's launch files, not from `just launch`. On a
car, edit `speed_controller.param.yaml` instead. To try a controller without a car, use the
[RC Simulator](../rc-simulator.md).

## Lateral Control

Steering is open loop: the car has no steering angle sensor, and the actuator does not read
the IMU. Each tick:

1. The commanded tire angle is clamped to `max_steer_angle`.
2. It passes a low-pass filter (factor 0.3, fixed in the code).
3. The Ackermann model gives the two front wheel angles, and their average drives the servo.
   With wheelbase $L$, track $T$ and $R = L / \tan|\delta|$:

    $$
    \bar\delta = \tfrac{1}{2}\left(\arctan\frac{L}{R - T/2} + \arctan\frac{L}{R + T/2}\right)
    $$

4. The average is converted to counts and clamped to `min_steer` and `max_steer`:

    ```
    pwm = init_steer + int(average_angle * tire_angle_to_steer_ratio)
    ```

With `steer_deadband` set, an angle below `steer_deadband_min_angle` stays centred, and a
larger one starts at the edge of the dead band. When control commands stop, the steering
returns to the centre.

| Parameter | Default | File |
|---|---|---|
| `init_steer` | 489 | `actuator.yaml`, [set per car](./hardware.md#steering-servo) |
| `min_steer`, `max_steer` | 439, 539 | `actuator.yaml`, set per car |
| `tire_angle_to_steer_ratio` | -1000.0 counts/rad | `actuator.yaml`, set per car |
| `steer_deadband` | 0 counts | `actuator.yaml`, set per car |
| `steer_deadband_min_angle` | 0.01 rad | `actuator.yaml` |
| `max_steer_angle` | 0.349 rad | `vehicle_info.param.yaml` |
| `wheel_base` | 0.319 m | `vehicle_info.param.yaml` |
| `wheel_tread` | 0.263 m | `vehicle_info.param.yaml` |

## Parameters Without Effect

`actuator.yaml` also sets `velocity_measurement_filter_alpha`,
`velocity_command_filter_alpha`, `pwm_output_alpha` and `steering_speed`. The node loads
them, but no output depends on them. Changing them does nothing.

## Velocity Estimation

`velocity_report_node` times the magnets on a rear wheel. The speed is the distance covered
by the magnets of the last `speed_window` seconds, divided by the time they span:

$$
v = \frac{(N - 1)\,\pi d / M}{t_N - t_1}
$$

with $d$ the wheel diameter, $M$ the magnets per turn, and $N$ the magnets counted, at
least `min_edges`.

- After a stop, the speed reads 0 until `min_edges` magnets have passed.
- It rises at most `max_accel`, so a wheel rocking on a magnet does not read as speed.
- When magnets come later than expected, the reported speed drops at once.
- After 0.5 s without a magnet it reads 0.

| Parameter in `velocity_report.yaml` | Default | Meaning |
|---|---|---|
| `pin` | 16 | signal pin, BOARD numbering |
| `wheel_diameter` | 10.5 cm | rear wheel |
| `markers_per_rotation` | 12 | magnets per turn |
| `rate` | 20.0 Hz | report rate |
| `speed_window` | 0.3 s | time the speed is averaged over |
| `min_edges` | 3 | fewest magnets for a speed |
| `max_accel` | 3.0 m/s² | fastest rise of the reported speed |
| `burst_gap` | 0.003 s | quiet time that ends one burst of edges |
| `active_level` | 0 | level that means a magnet is present |
| `gap_median_window` | 3 | used only when `speed_window` is 0 |

## Debug Topics

All are under `/autosdv/actuator_node/debug/`. `enable_debug_publishing` (default `true`)
controls the first three.

| Topic | Content |
|---|---|
| `pwm_values` | `data[0]` motor PWM, `data[1]` steering PWM |
| `pid_values` | `data[0]` target speed, `[1]` measured speed, `[2]` target tire angle, `[3]` applied average angle, `[4]` P, `[5]` I, `[6]` D, `[7]` offset from neutral |
| `control_values` | `data[0]` offset from neutral, `data[1]` 1 when the target is backward |
| `mode` | the mode, with the reason of a safety stop: `override_brake:command_timeout` |
| `esc_state` | the ESC state |

The reasons are `emergency`, `command_timeout`, `velocity_timeout`, `controller_fault` and
`wheel_speed`. `gear_manager_node` reads `pwm_values`, so the gear status needs debug
publishing on. `mode` and `esc_state` are published on change and kept for late
subscribers; add `--qos-durability transient_local` to `ros2 topic echo` to see the
current value.

## Related

- [Overview](./overview.md): nodes, topics and safety stops
- [Hardware](./hardware.md): the measured values of each car
- [Tuning & Testing](./tuning-and-testing.md): tools and troubleshooting
