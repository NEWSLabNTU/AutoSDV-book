# Hardware Details

Electrical and PWM characteristics of the actuators and wheel speed sensor. Parts:
[Core Components](../../reference/hardware/core-components.md); connections:
[Wiring Diagrams](../../reference/hardware/wiring-diagrams.md); mounting:
[Vehicle Assembly](../../getting-started/hardware-assembly.md).

## PCA9685 PWM Driver

| Property | Value | Parameter in `actuator.yaml` |
|---|---|---|
| I2C address | 0x40 | `i2c_address` (64) |
| I2C bus | 7, `/dev/i2c-7` on the AGX Orin | `i2c_busnum` |
| PWM frequency | 60 Hz, a period of 16.67 ms | `pwm_freq` |
| Resolution | 12 bits, 4096 counts per period | |
| Channel 0 | motor ESC | |
| Channel 1 | steering servo | |

Every PWM value in this manual is a count out of 4096; one count is about 4.07 μs, so 370
is a 1.51 ms pulse.

**The board holds its last pulse.** If the software dies without writing neutral, the ESC
and servo keep receiving the last command.

The board answers if this prints `40`:

```bash
sudo i2cdetect -y 7
```

The user running the stack must be in the `i2c` group:

```bash
sudo usermod -a -G i2c $USER    # then log out and back in
```

## Motor ESC

The ESC takes a PWM count, not a speed, and is not linear:

- **Forward has hysteresis.** A stopped car needs `forward_start_pwm` to start; a moving one
  keeps driving down to `forward_hold_pwm`. The gap is the dead band.
- **Neutral is a band** around `init_pwm` where the car does not move.
- **Below the band the ESC brakes**; it does not reverse.
- **Reverse must be armed**: a pull to `reverse_arm_pwm` or lower, then a return near
  neutral. Armed, the car starts backward at `reverse_start_pwm` and stops at
  `reverse_stop_pwm`; a command at `forward_start_pwm` disarms it.

A stopping brake must therefore stay above `reverse_arm_pwm`, or every stop arms reverse.

| Parameter | `car_a` | `car_b` | `car_c` | `sim` |
|---|---|---|---|---|
| `init_pwm` (neutral, the stop) | 380 | 390 | 385 | 370 |
| `brake_pwm` | 360 | 365 | 375 | 340 |
| `forward_start_pwm` | 385 | 395 | 400 | 376 |
| `forward_hold_pwm` | not measured | not measured | 390 | 375 |
| `reverse_stop_pwm` | 375 | 385 | 380 | 365 |
| `reverse_start_pwm` | 365 | 380 | 375 | 355 |
| `reverse_arm_pwm` | 345 | 355 | 340 | 335 |

- The physical cars were measured in 5-count steps. Their `brake_pwm` is provisional:
  braking without arming reverse is untested.
- The motor clamp, `min_pwm` 360 to `max_pwm` 470, is the same for every car.
- The PWM for a given speed varies with battery charge, load and floor, so there is no
  PWM-to-speed table; the actuator [closes the loop](./control-details.md#speed-controller)
  on the wheel speed.

The authority is each car's [`actuator.param.yaml`](./overview.md#per-car-files). State
machine and measurements: [`esc-pwm-model.md`]([[ autosdv_src ]]/docs/design/esc-pwm-model.md).
To measure a car, follow
[ESC PWM Points](../../tutorial/09-drive-the-vehicle.md#step-2-esc-pwm-points).

## Steering Servo

| Parameter | `car_a` | `car_b` | `car_c` | `sim` |
|---|---|---|---|---|
| `init_steer` (straight) | 489 | 400 | 400 | 489 |
| `min_steer` to `max_steer` | 394 to 584 | 330 to 470 | 320 to 480 | 439 to 539 |
| `tire_angle_to_steer_ratio` (counts/rad) | -249 | -166 | 132, not measured | -1000, the default |
| `steer_deadband` (counts) | 0 | 0 | 13 | 0 |
| A higher count turns | right | right | left | |

- **The direction differs between cars.** Autoware's tire angle is positive to the left, so
  a car whose higher counts turn right has a negative ratio.
- **Do not use the default ratio on a car.** At -1000 counts/rad with a 50-count window,
  every command above 0.05 rad (about 3°) is full lock. See
  [known configuration defects, item 8]([[ autosdv_src ]]/docs/known-config-defects.md).
- **On car C the wheels follow the servo only while rolling**, and its servo has a dead
  band around the centre where the wheels do not move.
- The steering limit (`max_steer_angle`, 0.349 rad), `wheel_base` (0.319 m) and
  `wheel_tread` (0.263 m) are common to all cars, in `vehicle_info.param.yaml`, which the
  planner also reads.

To measure a car, follow
[Steering Calibration](../../tutorial/09-drive-the-vehicle.md#step-3-steering-calibration).

## Wheel Speed Sensor

A KY-003 Hall effect module on one rear wheel.

| Property | Value | Parameter in `velocity_report.yaml` |
|---|---|---|
| Signal pin | 16, BOARD numbering | `pin` |
| Magnets per wheel turn | 12 | `markers_per_rotation` |
| Wheel diameter | 10.5 cm | `wheel_diameter` |
| Distance per magnet | 2.75 cm, about 36 magnets per metre | |
| Output | LOW while a magnet is under the sensor | `active_level` (0) |
| Gap to the magnets | under 5 mm | |
| Supply | 5 V; the sensor chip is specified from 4.5 V | |

- **It has no direction**: the reported speed is never negative.
- **It cannot see a creep**: below about 0.055 m/s it reports 0.
- **It chatters**: each magnet switches the output twice, each switch a burst of edges; the
  node counts one burst per magnet.
- **It reads nothing on a stand**: lifted, the suspension drops the wheel away from the
  sensor. Test on the floor.
- The LED lights as a magnet passes; an LED flashing while the pin stays LOW means the
  signal does not reach the Jetson.

From edges to speed:
[Velocity Estimation](./control-details.md#velocity-estimation).

## Related

- [Overview](./overview.md): nodes, topics and safety stops
- [Control Details](./control-details.md): how these values are used
- [Tuning & Testing](./tuning-and-testing.md): tools to test each part
