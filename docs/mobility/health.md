# Health

`mobility_health` shows whether data comes from all four wheels and commands go to all four. It only listens, so it runs
beside any target and never changes behaviour. The same information for the controller is in `mobility/state` and
`mobility/diagnostics`.

![The checks in order: feedback, setpoints, effort, e-stop, cmd_vel](diagrams/health-states.svg)

*The order in which `mobility_health` judges. The first problem found names the state.*

```bash
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=mobility_health   # beside a running stack
ros2 topic echo /mobility/health
```

## Message

`mobility/health` is a `DiagnosticArray` at 2 Hz. The first status, `mobility/health`, is the whole drive. One status per wheel
follows: `mobility/health/fl`, `fr`, `bl`, `br`.

| Status | Values |
|---|---|
| `mobility/health` | `state`, `estop`, `cmd_vel_age` (s), `cmd_vel_rate` (Hz), `setpoint_age`, `setpoint_rate`, `drive_state`, `drive_reason` |
| `mobility/health/<wheel>` | `feedback_state`, `feedback_age` (s), `feedback_rate` (Hz), `feedback_absent`, `command_state`, `command_age`, `command_rate`, `command_absent` |

Ages have two decimals or `never`. Rates have one decimal. Each link of a wheel (feedback in, effort out) is `ok` (both joints
fresh), `missing` (one joint fresh, the other not), `stale` (it came, then stopped), `never_seen` or `remote`.

## Dynamic mode

With `control_mode: dynamic` the wheel row also carries the guard values of the wheel's two joints, read from `mobility/diagnostics`
of `wheel_controller` and kept for 2.0 s. A value older than that is left out.

| Key (with `steer_` or `drive_` in front) | Meaning |
|---|---|
| `guard_state` | `ok`, `limited`, `overload` or `hold_hot` |
| `current`, `current_source` | A that heats the model, from the `sensor` or the `model` |
| `heat` | 1 is the continuous rating held for long |
| `duty_low`, `duty_high` | the duty window of the joint |
| `traction_limited`, `sensor_mismatch` | `True` or `False` |

A guard that is not `ok`, a limited traction or a sensor mismatch makes the wheel row WARN and adds words such as
`drive guard overload` to its message. A feedback or command fault still makes it ERROR. See
[park-retreat-and-guard](park-retreat-and-guard.md).

## States of the drive

| State | Level | Reads as |
|---|---|---|
| `ok` | ok | all wheels send data and receive commands |
| `wheel_silent` | error | no data from some wheels while the others answer |
| `commands_lost` | error | no data from any wheel while setpoints and effort flow: commands do not reach the wheels |
| `no_feedback` | error | no data from any wheel and the commands stopped too: look upstream |
| `no_setpoints` | error | `swerve_kinematics` is quiet |
| `no_commands` | error | `wheel_controller` is quiet or leaves a wheel out of the effort |
| `estop` | warn | the e-stop holds or cuts the wheels on purpose |
| `cmd_vel_silent` | warn | `cmd_vel` stopped while its last command asked for motion |
| `idle` | ok | `cmd_vel` is quiet after a zero, or has not come yet |

The first problem in the order feedback, setpoints, effort, e-stop, `cmd_vel` names the state. The reasons of all problems are
joined, so the upstream cause shows beside the symptom. A plain `idle` never hides a fault. With the e-stop on, a silent `cmd_vel` is no news.

## Timeouts

| Parameter | Default | Meaning |
|---|---|---|
| feedback | 0.2 s | `feedback_timeout` of `wheel_controller` in `loops.yaml`, so a wheel is stale in both at the same moment |
| `command_timeout` | 0.3 s | effort command per joint |
| `setpoint_timeout` | 0.3 s | wheel setpoints |
| `cmd_vel_timeout` | 0.5 s | body command |
| `rate_window` | 2.0 s | window of the rates |

With `remote: true` no effort arrives, so the command links read `remote`, are not judged and `no_commands` never occurs.
`mobility.launch.py` sets it together with `remote` of `wheel_controller`.
