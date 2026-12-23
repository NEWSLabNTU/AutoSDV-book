# RC Simulator

`just sim rc` drives a simulated car through the car's own vehicle interface: Autoware
plans and controls as on the car, the real actuator node produces PWM counts, and a model
of the car (ESC, motor, battery, tyres, hall sensor) answers with wheel-sensor edges and a
pose. No car, sensors or GPU are needed.

![What just sim rc runs](../figures/diagrams/rc-sim.webp)

## Simulator Comparison

| simulator | command | real | simulated or missing |
|---|---|---|---|
| [Planning simulation](../tutorial/02-planning-simulation.md) | `just coss planning-sim` | planning, control | the vehicle is a simple motion model; no vehicle interface |
| **RC simulator** | `just sim rc` | planning, control, vehicle interface | the car and its motor; no sensing, localization or perception |
| [Logging simulation](../tutorial/03-logging-simulation.md) | `just coss logging-sim` | sensing, localization, perception | a recorded drive; nothing is driven |

It covers everything between Autoware's command and the wheels: the speed controller, the
ESC's dead band, braking, stopping on a line, the actuator's safety behaviour.

## Usage

```bash
just sim rc
just sim rc rviz:=false
just sim rc map:=data/my_site      # your own map directory
```

In RViz, set a **2D Goal Pose** at the end of the track and engage. The initial pose is
set for you: the track's start, or on your own map the origin, facing +x. On a closed
loop, a goal about 1 m behind the start drives a whole lap. The `play_launch` web UI is on
port 8081; set `RC_SIM_WEB_ADDR` (e.g. `127.0.0.1:8092`) if another stack uses it.

## Launch Arguments

| argument | default | meaning |
|---|---|---|
| `map:=DIR` or `track:=DIR` | a 131 m straight | the map directory (two names, one argument) |
| `speed_controller_params:=` | empty | speed-controller settings for this run, as a YAML mapping: `'{kp_speed: 15.0, max_pwm_offset: 100}'` |
| `enable_object_recognition:=true` | `false` | lets dummy objects placed in RViz reach the planner |
| `real_time_factor:=` | `1.0` | speed of the simulated clock |
| `lockstep:=` | `true` | the clock waits for the speed loop, so load slows the simulation instead of skipping control steps |
| `rviz:=` | `true` | `false` runs without RViz |

The simulated car is the `sim` instance of `individual_params` (`vehicle_id:=sim`), never
a physical car, and cannot be changed from the command line.

## Differences from the Car

- **Speed limits are raised** to 11.5 m/s and 2.5 m/s² (the car's stack: 4.17 m/s and
  1.0 m/s²), to exercise the speed controller over its whole range.
- **The motor is much stronger**, topping out at about 12 m/s; its values are typical
  figures, not measurements of an AutoSDV car.
- **Tuning does not transfer.** The simulator's controller time step is the loop period;
  the car's default launch uses the time since the last speed report, which makes the
  same `ki_speed` about three times stronger. Tune the car on the car:
  [Tutorial 9](../tutorial/09-drive-the-vehicle.md).
- **The pose is exact**: no localization can go wrong.

## Resource Use

Without RViz on four CPU cores: about 2.6 GiB of memory and 1.6 cores.

## Troubleshooting

| symptom | cause, or remedy |
|---|---|
| The simulation runs slower than real time | normal under load with `lockstep:=true`: the clock waits for the speed loop |
| Timing is off after the computer was suspended or a node paused | a pause longer than 2 s ends the clock handshake for the rest of the run; restart the simulator |
| A dummy object is ignored | add `enable_object_recognition:=true` |
| The web UI does not open | port 8081 is taken; set `RC_SIM_WEB_ADDR` |
