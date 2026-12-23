# 9. Vehicle Actuation and Speed Control

Make the car drivable before anything drives it on its own. You check the wheel-speed
sensor, measure the motor's PWM points and the steering servo's centre and ends, write
them into the car's own parameter file, drive the car by hand through the vehicle
interface, and tune the speed controller that every later chapter relies on.

| | |
|---|---|
| **You will** | check the hall sensor, measure the ESC's PWM points and dead band, calibrate the steering, fill the car's `individual_params` files, drive by hand from the keyboard, step-test and tune `AckermannSpeedPID` |
| **You need** | an AutoSDV car with its sensors brought up; a stand that lifts the rear wheels; about 5 m of clear, flat floor; a tape measure and chalk; a transmitter and a person to hold it |
| **Time** | one session for the measurements; then as many step tests as the batteries allow |
| **Builds on** | [7. ROS 2](07-ros2-instrumenting-a-drive.md), [8. Sensor Bring-up](08-bring-up-sensors.md), [On the Vehicle](../running/on-the-vehicle.md) |

## Command Path

Autoware's controller ends at one topic, `/control/command/control_cmd`: a target
speed and a tire angle. Everything below it is AutoSDV's vehicle interface, in
`autosdv_vehicle_interface`, and it is what this chapter calibrates.

![How a command reaches the wheels: control_cmd to actuator_node, over I2C to the PCA9685, channel 0 to the ESC and motor, channel 1 to the steering servo; the KY-003 hall sensor feeds velocity_report_node, whose speed goes to the actuator and Autoware; steering_status_node echoes the command](../figures/diagrams/command-path.webp)

- **The motor is open-loop hardware.** The ESC takes a PWM count, not a speed. The
  actuator closes the loop itself: its speed controller turns the target speed and the
  hall sensor's speed into a count, 100 times a second.
- **The steering is open-loop, full stop.** The car has no steering-angle sensor. The
  actuator converts the tire angle to servo counts,
  `pwm = init_steer + int(average_angle * tire_angle_to_steer_ratio)`, clamped to
  `min_steer..max_steer`, and `steering_status` republishes the **command** as if it
  were a measurement. Autoware's controller therefore sees exactly the angle it asked
  for, right or wrong.
- **The actuator stops the car on its own** when commands stop for 0.3 s
  (`control_cmd_timeout`) or speed reports stop for 0.5 s (`velocity_timeout`): brake,
  then neutral, steering centred.

Defaults live in [`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_interface/params/actuator.yaml`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/blob/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_interface/params/actuator.yaml).
What differs between physical cars lives in Autoware's instance layer,
`src/param/autoware_individual_params/individual_params/config/<vehicle_id>/autosdv_vehicle/`,
loaded after the defaults so the car's values win:

| file | holds |
|---|---|
| `actuator.param.yaml` | the ESC's PWM points, the servo's centre and ends, the steering ratio and dead band |
| `speed_controller.param.yaml` | the car's tuning of `AckermannSpeedPID`: gains, `esc_deadzone_compensation`, `drive_floor_pwm` |

The instances shipped are `car_a`, `car_b`, `car_c` and `sim` (the simulated nominal
car, never a physical one). Every launch that drives a car takes `vehicle_id:=<car>`
and has no default: the cars stop at different counts (A 380, B 390, C 385), and the
wrong file drives a car instead of stopping it.

!!! danger "Before the motor turns"
    - A second person holds the **transmitter** for every powered test and can cut the
      throttle at once.
    - PWM measurements are done with the **rear wheels off the floor**, the car on its
      stand, hands away from the wheels.
    - **Never command more than 10 counts below neutral.** Further down the ESC arms
      reverse, and the next low command drives the car backward.
    - Only one program may drive the motor at a time. Stop `just launch` before any tool
      in this chapter: the stack's own actuator and `vehicle_cmd_gate` would fight it.

## Step 1: Wheel Speed Sensor Check

The speed controller is only as good as `/vehicle/status/velocity_status`. The KY-003
times 12 magnets on a rear wheel of 10.5 cm (`params/velocity_report.yaml`), about 36
pulses per metre. Check it alone first, with nothing driving the motor:

```bash
cd ~/AutoSDV
python3 scripts/testing/speed_control/hall_edges.py 45    # then push the car along the floor
```

Expect rising and falling counts that match, roughly 36 rising edges per metre pushed.
Do this **on the floor**: on the stand the suspension drops the wheel away from the
sensor and it reads nothing. A pin that stays LOW while the module's LED flashes means
the signal is not reaching the Jetson; check the wiring to BOARD pin 16.

## Step 2: ESC PWM Points

The ESC is not a linear amplifier. From rest it does nothing until the command reaches
a **forward start** point; once moving it keeps driving down to a lower **forward
hold** point; below a still band around neutral it **brakes**, and it reverses only
after an arming pull far below neutral. A stop is a count inside the band where
nothing moves.

![The simulated car's PWM line](../figures/labs/lab2/pwm-line.webp)

*The PWM line of the simulated car (`sim`): neutral 370, still band 365-375, forward
start 376 from rest, forward hold 375 once moving, brake below. A real car has the same
marks at its own counts: car C is still from 380 to 390, starts at 400 and holds above
390.*

Put the car on its stand, stop the stack, and drive the PCA9685 directly:

```bash
python3 scripts/control/keyboard_pwm_control.py --vehicle-id car_c --motor-step 1
#   w / s : motor one count up / down       q : stop (brake, then neutral)
#   a / d : steering up / down              e : steering centre       h : help
```

It reads the car's neutral and limits from its `individual_params` and prints them.
Write down the neutral it starts at, $n$, then:

1. Press `w` one count at a time, about 2 s apart, until the wheels start: **forward
   start** (`forward_start_pwm`).
2. Go about 10 counts higher, then press `s` one count at a time until the wheels stop
   driving and coast: **forward hold** (`forward_hold_pwm`), the highest count at which
   a moving car coasts.
3. With the wheels turning at about $n + 15$, step down to $n - 3$, then $n - 5$, then
   $n - 8$, returning to $n + 15$ between tries. Below the brake point the wheels stop
   sharply; at it and above they coast. Stay within 10 counts of neutral.
4. Check neutral itself: from rest, at $n$, nothing moves. If the wheels creep, $n$ is
   outside the still band; try another value with `--stop`, which overrides the file's
   neutral for this run only.

The dead band is the gap from forward hold to forward start: the counts where a
stopped car stays stopped and a moving car keeps moving. On car C it is 391-399. On
the floor the car needs a few counts more than on the stand, which is why Step 6 tunes
on the floor.

The reverse thresholds (`reverse_stop_pwm`, `reverse_start_pwm`, `reverse_arm_pwm`)
need the arming pull this chapter forbids; cars A, B and C already carry them. Leave
them at 0 (not measured) on a new car. With them set, the actuator refuses a profile
whose `brake_pwm` could arm reverse and never reverses the car unasked.

## Step 3: Steering Calibration

Still on the stand, with `keyboard_pwm_control.py`, measure the servo per car. These
are the values that differ between cars, and the only ones you set:

| value | how to measure | key |
|---|---|---|
| centre | the count at which the front wheels point straight ahead (`e` returns to it) | `init_steer` |
| ends | step `a` and `d` until the wheels stop turning further: the lock on each side | `min_steer`, `max_steer` |
| direction | whether a **higher** count turns the car right or left | the sign of `tire_angle_to_steer_ratio` |
| dead band | counts around the centre where the wheels do not move, if any (car C: about 13) | `steer_deadband` |

**The direction differs between cars**, and the known "steering reversed" issue is
this sign. Autoware's tire angle is positive to the **left**. On cars A and B a higher
count turns right, so their ratio is negative; on car C a higher count turns left, so
its ratio is positive. The tool's own `a`/`d` labels assume one direction, so trust
the wheels, not the labels.

**The ratio needs circles on the floor.** `actuator.yaml`'s default of -1000 counts/rad
is suspected to be several times too large: with a 50-count window it reaches full
lock at 0.05 rad (about 3°), so every larger command is full lock. Measure it instead:

1. On the floor, hold the steering at an offset $k$ counts from the centre (`a`/`d`),
   drive one slow full circle (`w` just past forward start), and mark the rear axle's
   centre with chalk every quarter turn.
2. Measure the circle's radius $R$ at the rear axle, and repeat on the other side.
3. The actuator multiplies the ratio by the Ackermann **average** wheel angle. With
   wheelbase $L = 0.319$ m and track $T = 0.263$ m:

$$
\bar\delta = \tfrac{1}{2}\left(\arctan\frac{L}{R - T/2} + \arctan\frac{L}{R + T/2}\right),
\qquad
\text{ratio} = \pm\frac{k}{\bar\delta}
$$

with the sign from the direction row above. Car A, for example, drove $R = 0.815$ m at
95 counts: $\bar\delta = 0.381$ rad, ratio $-249$.

**Leave alone** the geometry in
[`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_description/config/vehicle_info.param.yaml`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/blob/74bf51356db4c721a799f025149472d4daa8ba4a/autosdv_vehicle_description/config/vehicle_info.param.yaml):
`wheel_base`, `wheel_tread` and `max_steer_angle` (0.349 rad) are shared by all cars
and are what the planner sizes every trajectory against. The actuator reads them from
there; do not copy them into a car file.

## Step 4: Per-Car Parameter Files

Put what you measured in the car's `actuator.param.yaml`. Car C's, abridged:

```yaml
# individual_params/config/car_c/autosdv_vehicle/actuator.param.yaml
/**:
  ros__parameters:
    init_pwm: 385            # neutral, the middle of the still band 380..390
    brake_pwm: 375           # the stopping brake: within 10 counts of neutral
    forward_start_pwm: 400
    forward_hold_pwm: 390
    reverse_stop_pwm: 380
    reverse_start_pwm: 375
    reverse_arm_pwm: 340
    init_steer: 400
    min_steer: 320
    max_steer: 480
    steer_deadband: 13
    tire_angle_to_steer_ratio: 132.0   # provisional: not yet measured on car C
```

Write a comment beside each value saying when and how it was measured; the shipped
files do, and that is how the next person knows which numbers to trust. A value not
measured stays out of the file (or at 0 for the ESC thresholds), so the default
applies and nobody mistakes it for a measurement.

For a **new car**, copy an existing instance directory, for example
`config/car_c` to `config/car_d`, replace the values, and run `just build` so the new
files are installed. Editing an existing file needs no rebuild (the workspace is built
with `--symlink-install`), only a restart of whatever reads it.

## Step 5: Manual Driving

Now drive through the vehicle interface rather than around it. Put the car on the
floor with space ahead, the transmitter in hand, and start the vehicle interface on its
own, with no Autoware:

```bash
just control basic vehicle_id:=car_c     # terminal 1: actuator, velocity_report, gear manager, ZED for its IMU
just tool controller                     # terminal 2: a keyboard window (needs a display)
```

In the controller window, choose the **Direct (Bypass)** output preset, which
publishes to `/control/command/control_cmd` itself, click the window to focus it, press
`x` for DRIVE, and drive:

| key | does |
|---|---|
| Up / Down | target speed up / down by 0.1 m/s (at most 1.0 m/s) |
| Left / Right | tire angle 1° left / right |
| Enter | steering centred |
| Space | stop (target 0) |

The step and the cap come from [`src/vehicle/control_test/config/keyboard_control.yaml`]([[ autosdv_src ]]/src/vehicle/control_test/config/keyboard_control.yaml).
Check three things:

- **Left turns left.** If Left turns the car right, the sign of
  `tire_angle_to_steer_ratio` is wrong (Step 3).
- **Enter drives straight.** If not, `init_steer` is off centre.
- **Space stops the car** without rolling backward: brake while faster than
  `brake_threshold` (0.2 m/s), then neutral.

`just control basic` loads the same files as the full stack: `actuator.yaml`, the car's
`actuator.param.yaml`, then its `speed_controller.param.yaml`. A car whose tuning file is
still empty runs on the default gains with no dead-band compensation, and may lurch and
coast at 0.1-0.3 m/s; that is what Step 6 fixes, not a fault in this step.

??? note "The `just control straight` recipe"
    With `just control basic` running, it replays `straight_10m.yaml` open-loop: up to
    0.8 m/s over 2 s, about 10 m in all, then a held stop. It has no distance, overspeed
    or stall guard, so keep the transmitter in hand and leave more than 10 m clear. Step 6
    uses a guarded step test instead.

## Step 6: Speed Controller Tuning

The car's default speed controller is `AckermannSpeedPID`. In its active mode, with
$e = v^* - v$:

$$
\mathrm{PWM} = n + \mathrm{clip}_{\pm m}\left(K_p e + K_i \int e\,dt - K_d \dot v\right)
$$

with $n$ the car's neutral and $m$ half its PWM range. It has no feed-forward: the
command starts at neutral and the integral must carry it through the dead band. The
shell around it handles stopping: with a target near zero it brakes (`brake_pwm`) while
the speed is above `brake_threshold`, and holds neutral once the speed is below
`full_stop_threshold` (0.1 m/s).

**The dead band, compensated.** Without help the PID climbs through the dead band on
its integrator, the car lurches when it crosses forward start, the PID backs off to
forward hold or below, the ESC lets go, the car coasts, and it repeats: a stick-slip
cycle that retuning only speeds up. `esc_deadzone_compensation` breaks it. For a
positive target the PID's zero moves to just above forward hold, so the ESC keeps
driving, and from rest the command starts at forward start. `drive_floor_pwm` raises
that floor when rolling friction needs more; it must lie between `forward_hold_pwm` and
`forward_start_pwm`. The compensation **needs both measured** (Step 2): the actuator
refuses to start with it on and `forward_hold_pwm` missing.

### Step Test

The test runs only `velocity_report` and the actuator, loaded the way the stack loads
them (`actuator.yaml`, the vehicle geometry, the car's `actuator.param.yaml`, then its
`speed_controller.param.yaml`), and publishes a speed profile onto
`/control/command/control_cmd` in place of Autoware. Stop the stack first, put the car
on the floor with 3 m clear ahead, transmitter in hand:

```bash
scripts/testing/speed_control/run_trial.sh car_c base                     # the car's current tuning
scripts/testing/speed_control/run_trial.sh car_c kp8 -p kp_speed:=8.0 -p ki_speed:=4.0
```

Arguments before `--` are actuator parameter overrides, so you can try a setting
without editing a file; after `--` they go to `step_test.py` (`--help` lists them). The
default profile is 2 s stopped, 3 s at 0.3 m/s, 3 s at 0.5 m/s, 3 s stopped. Its guards:

| guard | default |
|---|---|
| motor PWM cap | `forward_start_pwm + 10`; `MAX_PWM=` raises it to `+ 25` at most |
| distance | aborts at 2.7 m of 3 m (`--max-distance`, `--stop-margin`) |
| overspeed | above 1.0 m/s for 3 consecutive reports (`--overspeed`) |
| stall | PWM at `forward_start_pwm + 3` or more with no speed for 1.5 s |
| lost speed | no report for 0.5 s |
| run time | 20 s; the whole test is killed at 30 s |

It refuses a car with no measured `forward_start_pwm`. To test closer to the speed the
later chapters drive, ramp as the planner does and allow more room and PWM (car C's
numbers):

```bash
MAX_PWM=415 scripts/testing/speed_control/run_trial.sh car_c ramp08 -- \
    --profile 0:1,0.8:4,0:3 --ramp 0.5 --max-distance 5.0
```

### Response Curves

`step_test.py` prints one line per step: steady mean and error, standard deviation,
rise time, peak, and the PWM range over the step's last two seconds. Every 20 ms sample
goes to `tmp/speed_control/<car>/<name>.csv`: target, speed, PWM, the P, I and D terms,
the actuator's mode and the ESC state. Open it with `just tool plotjuggler` (load the
CSV, `t` as the time axis), or watch live with PlotJuggler's ROS 2 topic subscriber:

| plot | topic |
|---|---|
| target speed | `/control/command/control_cmd/longitudinal/velocity` |
| measured speed | `/vehicle/status/velocity_status/longitudinal_velocity` |
| motor PWM (`data[1]` is the steering) | `/autosdv/actuator_node/debug/pwm_values/data[0]` |
| P, I, D terms | `/autosdv/actuator_node/debug/pid_values/data[4]`, `[5]`, `[6]` |
| mode, ESC state | `/autosdv/actuator_node/debug/mode`, `/autosdv/actuator_node/debug/esc_state` |

Change one setting at a time, in small steps:

| the speed curve shows | adjustment |
|---|---|
| a long wait at the start before the car moves | raise `ki_speed`, or turn on `esc_deadzone_compensation` |
| a lurch at the start, then a coast, repeating | `esc_deadzone_compensation: true`; check `drive_floor_pwm` |
| the speed oscillating about the target | lower `kp_speed` |
| a speed that settles slightly below the target | raise `ki_speed`, or `integral_limit` if the I term sits at its limit |
| overshoot after a start or a load change | lower `ki_speed` or `integral_limit` |
| the motor stopped mid-run, log says no wheel speed | the hall sensor (Step 1), not the gains |

The PWM for a given speed drifts as the battery drains, so a fixed map cannot replace
the integrator; re-run `base` on a fresh and a tired pack before you call it done.

### Saving the Tuning

Write the tuning into the car's own file. Car C's, measured with these tests:

```yaml
# individual_params/config/car_c/autosdv_vehicle/speed_controller.param.yaml
/**:
  ros__parameters:
    kp_speed: 12.0
    ki_speed: 6.0
    esc_deadzone_compensation: true
    drive_floor_pwm: 397      # inside forward_hold_pwm (390) .. forward_start_pwm (400)
```

An empty file (`ros__parameters: {}`, as cars A and B ship) means the defaults in
`actuator.yaml`: `kp_speed` 12.0, `ki_speed` 10.0, `kd_speed` 0.001, `integral_limit`
50, `enable_conditional_integration` true, `derivative_filter_alpha` 0.15, no
compensation.

## Step 7: Full-Stack Verification

`just launch` starts the vehicle interface through
`autosdv_vehicle_launch/launch/vehicle_interface.launch.xml`, which loads both car
files in the same order as the step test. Confirm it on the running stack:

```bash
just launch vehicle_id:=car_c                              # terminal 1
ros2 param get /autosdv/actuator_node kp_speed             # terminal 2: your value
ros2 param get /autosdv/actuator_node esc_deadzone_compensation
```

From here the stack's speed limit applies as well: `autosdv_speed_limit` publishes a
default limit of 3 km/h (0.83 m/s). Try settings with `run_trial.sh`'s `-p` overrides;
`just launch` reads only the car's file and ignores `speed_controller_params:=`.

## Troubleshooting

| symptom | cause, or remedy |
|---|---|
| `hall_edges.py` counts nothing | the car is on its stand (the wheel drops away from the sensor), or the signal does not reach pin 16 |
| the actuator refuses to start, naming `vehicle_id` | every launch on a car needs `vehicle_id:=car_x`; there is no default |
| the actuator refuses the profile, naming `brake_pwm` or `init_pwm` | with reverse thresholds set, the brake must stay above `reverse_arm_pwm` and neutral inside `reverse_stop_pwm..forward_start_pwm - 1` |
| the actuator refuses `esc_deadzone_compensation` | `forward_hold_pwm` is not measured, or `drive_floor_pwm` is outside the dead band |
| the car creeps at neutral | `init_pwm` is outside the still band; re-measure (Step 2) |
| a stop leaves the car armed, the next start goes backward | the brake went too far below neutral; raise `brake_pwm` |
| the motor stops after 1 s and stays stopped until a stop command | the wheel speed check: driven 10 counts above forward start with no speed reported. Fix the sensor; for a deliberate lifted test, `ros2 param set /autosdv/actuator_node wheel_speed_check_enabled false` |
| Left turns the car right | the sign of `tire_angle_to_steer_ratio` |
| any steering command goes to full lock | the ratio is far too large (the -1000 default); measure it (Step 3) |
| the car lurches, coasts, lurches at low speed | the ESC dead band: `esc_deadzone_compensation: true` and a measured `drive_floor_pwm` |
| a parameter edit has no effect | the node was not restarted, you edited another car's file, or a new file was not installed (`just build`) |
| `run_trial.sh` says an actuator is already running | stop `just launch` or `just control basic` first |
| later, on the full stack, the car will not engage or move | `just tool preflight` names the first failing check |

## Results

A car whose motor, steering and wheel-speed sensor are measured, recorded with their
dates in its own `individual_params` files, driven by hand through the same vehicle
interface Autoware uses, and a speed controller tuned on the floor with the curves to
show why. Every later chapter drives through this. Next,
[10. LiDAR-Camera Calibration](10-lidar-camera-calibration.md) gives the
sensors their poses on this car.
