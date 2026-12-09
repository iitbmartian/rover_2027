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
absent), `stale` (it came, then stopped) or `never_seen`.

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

When several apply, their reasons are joined, so the upstream cause shows beside the symptom. Timeouts and the rate
window are in `config/health.yaml`.
