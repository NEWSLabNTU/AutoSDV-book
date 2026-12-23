# Minimum Risk Manoeuvre

A **minimum risk manoeuvre** (MRM) is the stop Autoware makes by itself when it can no
longer drive safely, active on every AutoSDV launch.

## Vehicle Stop Mechanisms

Several mechanisms can stop the car; tell them apart first when a stop is unexplained.

| Mechanism | Decided by | Reacts to |
|---|---|---|
| **MRM** | `mrm_handler`, from the diagnostic graph | the stack is unfit to drive: a silent topic, a failed module, lost localization |
| **AEB** | `autonomous_emergency_braking` | an obstacle in the predicted path |
| Command gate emergency | `vehicle_cmd_gate` | an emergency flag, or a stale heartbeat on the command path |
| Actuator safety stops | the [vehicle interface](./vehicle-control/overview.md#safety-stops) | no control command for 0.3 s, no speed report for 0.5 s, or a motor driven with no wheel speed |

This page covers the first.

## Trigger Chain

An MRM starts when *autonomous mode is no longer available*, a yes-or-no value computed from
a diagnostics tree:

1. **Every module's diagnostics** feed `diagnostic_graph_aggregator`.
2. **`diagnostic_graph_aggregator`** evaluates `/autoware/modes/autonomous`: map AND
   localization AND planning AND perception AND control AND vehicle AND system.
3. **`converter_node`** turns that into `/system/operation_mode/availability`.
4. **`mrm_handler`** starts an MRM when autonomous mode is unavailable, or when no
   availability message has arrived for `timeout_operation_mode_availability` (0.5 s).
5. **An MRM operator** carries the stop out.

**Any branch can stop the vehicle**: a silent perception node triggers an MRM as surely as a
localization failure. Read the whole graph, not only the suspect branch. The stop reaches
the car in two ways:

| Behaviour | Path |
|---|---|
| Comfortable stop | the operator publishes a velocity limit on `/planning/scenario_planning/max_velocity_candidates`, and the planner slows down |
| Emergency stop | the operator publishes `/system/emergency/control_cmd`, forwarded by `vehicle_cmd_gate`; the actuator also brakes directly on `/system/fail_safe/mrm_state` |

The graph is YAML files in
[`src/launcher/autosdv_launch/config/system/diagnostics/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/system/diagnostics):

| Launch | Graph |
|---|---|
| default | `autoware-main.yaml`, unchanged from Autoware |
| `pose_source:=mcl` | `mcl-main.yaml` |

The stock graph requires a point cloud map and an NDT matcher, which `mcl` lacks; the launch
file selects the graph itself.

## MRM Monitoring

Start with `just tool preflight`, which reads the MRM state and names the graph units
blocking autonomous mode; RViz and `just tool tui` do not show it.

| Topic | Shows |
|---|---|
| `/system/fail_safe/mrm_state` | the state and the behaviour |
| `/system/operation_mode/availability` | which modes are available |
| `/diagnostics_agg` | each diagnostic; `ros2 run rqt_robot_monitor rqt_robot_monitor` shows it in a window |

## MRM States

`/system/fail_safe/mrm_state` is an `autoware_adapi_v1_msgs/msg/MrmState`; `ros2 topic echo`
prints numbers:

| `state` | Meaning |
|---|---|
| 1 `NORMAL` | no manoeuvre |
| 2 `MRM_OPERATING` | a manoeuvre is running |
| 3 `MRM_SUCCEEDED` | the manoeuvre is complete and the vehicle is stopped |
| 4 `MRM_FAILED` | the manoeuvre could not be carried out |

| `behavior` | Meaning |
|---|---|
| 1 `NONE` | no manoeuvre selected |
| 2 `EMERGENCY_STOP` | hard braking |
| 3 `COMFORTABLE_STOP` | gentle deceleration |
| 4 `PULL_OVER` | leave the lane and stop |

**Rapid switching between `NORMAL` and `MRM_OPERATING` is a symptom** of a diagnostic flapping
in and out of ERROR, usually an intermittently late topic. Find it; do not tune the MRM
parameters.

## Vehicle Behaviour

| Behaviour | Enabled | Parameters |
|---|---|---|
| Pull over | no (`use_pull_over: false`) | |
| Comfortable stop | yes (`use_comfortable_stop: true`) | `min_acceleration` -1.0 m/s², jerk within ±0.3 m/s³ |
| Emergency stop | always | `target_acceleration` -2.5 m/s², `target_jerk` -1.5 m/s³ |

- **Expect an emergency stop, not a comfortable one.** A comfortable stop needs the same
  graph branches as autonomous mode, so a failed branch removes both.
- **The car brakes harder or softer than the parameters say**: on an emergency stop the
  actuator applies the car's `brake_pwm` for at most 1.5 s, then neutral, ignoring the
  acceleration.
- **A comfortable stop does not trigger the actuator's brake** unless the vehicle interface
  runs with `emergency_stop_on_any_mrm:=true`.
- Autoware sets the hazard light status on an emergency
  (`turning_hazard_on.emergency: true`); the car has no lamps.
- The emergency is not latched after its cause clears (`use_emergency_holding: false`).

## Parameter Locations

The MRM parameters in effect are Autoware's, in
[`src/launcher/autosdv_launch/config/system/`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/system):

- `mrm_handler/mrm_handler.param.yaml`
- `mrm_emergency_stop_operator/mrm_emergency_stop_operator.param.yaml`
- `mrm_comfortable_stop_operator/mrm_comfortable_stop_operator.param.yaml`

No launch argument sets them: edit the file there and restart the stack
([Parameter File Edits](customizing/settings.md#parameter-file-edits)). Files under
`/opt/autoware` are not read.

## Localization Accuracy Check

An uncertain pose also triggers an MRM: `localization_error_monitor` reports an error when the
pose's error ellipse is too large:

| Parameter | Value |
|---|---|
| `error_ellipse_size` | 1.5 m |
| `warn_ellipse_size` | 1.2 m |
| `error_ellipse_size_lateral_direction` | 0.3 m |
| `warn_ellipse_size_lateral_direction` | 0.25 m |

The check is active for every `pose_source`; the values are in
[`src/launcher/autosdv_launch/config/localization/localization_error_monitor.param.yaml`]([[ autosdv_src ]]/src/launcher/autosdv_launch/config/localization/localization_error_monitor.param.yaml).

!!! note "`mcl` has no check of the estimator itself"

    The particle filter publishes no diagnostic, so a filter that diverges silently raises
    none. The rate, accuracy and EKF checks still apply.

## Stop Diagnosis

`play_launch` writes one log per node. Start with the handler, then look for timed-out topics:

```bash
grep "MRM State" play_log/latest/node/mrm_handler/err
grep -E "timeout|ERROR" play_log/latest/node/topic_state_monitor_*/err | tail
```

| Cause | Sign | Remedy |
|---|---|---|
| The fused pose is late | `topic_state_monitor_pose_twist_fusion_filter_pose` reports a timeout, and the MRM switches on and off | check NDT's execution time and the CPU load. `/localization/pose_twist_fusion_filter/pose` should run near 50 Hz |
| No route | the MRM starts when you request autonomous mode | set the initial pose, wait for localization, set the goal, wait for a trajectory, then engage |
| No control command | `/control/command/control_cmd` is silent | check `/planning/scenario_planning/trajectory`: planning produced none, or it starts too far from the car |

A late pose also causes tracking errors and rejected trajectories in other logs, as
consequences. [`docs/guides/mrm_troubleshooting.md`]([[ autosdv_src ]]/docs/guides/mrm_troubleshooting.md) lists each failure's messages.

## MRM Without the System Component

No switch turns off MRM alone; `launch_system:=false` removes the whole system component,
diagnostic graph and monitors included:

```bash
just launch vehicle_id:=car_b launch_system:=false
```

Use it only on the bench, for sensing or perception alone. **Do not drive with it.**

## Related

- [Vehicle Control Overview](./vehicle-control/overview.md): the actuator's own safety stops
- [Localization Methods](./localization-methods.md): the `pose_source` values
- Autoware's
  [fail-safe design](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture/fail-safe/)
