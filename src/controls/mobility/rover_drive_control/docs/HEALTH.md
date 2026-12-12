# Drive health

`mobility_health` shows, for debugging, whether data comes from all four wheels and commands go to all four. It
listens only, so it runs beside any target.

```bash
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=mobility_health   # beside a running stack
ros2 launch rover_drive_control mobility_nodes.launch.py health:=true             # with the drive nodes
ros2 topic echo /mobility/health                                                  # or: rover ros2 topic echo ...
```

`mobility/health` is a `DiagnosticArray`. Its first status, `mobility/health`, is the whole drive: level, `state`
and a reason in words. One status per wheel follows (`mobility/health/fl`, `fr`, `bl`, `br`) with the age (s) and
rate (Hz) of the wheel's feedback and of its effort command. Each of the two is `ok`, `missing` (steer or drive is
absent), `stale` (it came, then stopped), `never_seen` or `remote` (the command link when the loops run on another machine,
not judged). With `control_mode: dynamic` each wheel row also holds the guard values of its two joints (`steer_guard_state`,
`drive_current`, `drive_heat`, ...), and the row warns while a guard is not `ok`: see
[docs/mobility/health.md](../../../../../docs/mobility/health.md#dynamic-mode).

| State | Level | Reads as |
|---|---|---|
| `ok` | ok | all wheels send data and receive commands |
| `wheel_silent` | error | no data coming from wheel fl, while the others answer |
| `commands_lost` | error | commands not reaching the wheels: setpoints and effort flow, and no feedback comes back |
| `no_feedback` | error | no data coming from any wheel, and the commands stopped too: look upstream |
| `no_setpoints`, `no_commands` | error | `swerve_kinematics` or `wheel_controller` goes quiet, or drops a wheel from the effort |
| `estop` | warn | the e-stop holds or cuts the wheels on purpose |
| `cmd_vel_silent` | warn | `cmd_vel` stopped while its last command asked for motion |
| `idle` | ok | `cmd_vel` is quiet after a zero, or still to come |

With `remote: true` in `configs/mobility/nodes/health.yaml` the wheel loops run on another machine (Unity in `setpoint` mode), so no
effort command comes here. The command links then read `remote` and are not judged, and `no_commands` is never
reported. `mobility.launch.py` sets it together with `remote` of `wheel_controller`.

When several apply, their reasons are joined, so the upstream cause shows beside the symptom. Timeouts and the rate
window are in `configs/mobility/nodes/health.yaml`. The one exception is the wheel feedback timeout: its owner is
`feedback_timeout` of `wheel_controller` in `configs/mobility/nodes/loops.yaml`, which health reads, so a wheel counts as stale
in both at the same moment.
