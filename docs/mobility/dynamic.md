# Dynamic mode

`control_mode` in `configs/mobility/nodes/loops.yaml` picks how `wheel_controller` runs its loops, read at start.
`classic` runs the eight PIDs. `dynamic` runs the same PIDs with the add-ons that `configs/mobility/nodes/dynamic.yaml` turns on.
It needs `remote: false` and the IMU on `imu/data`. `mobility.launch.py control_mode:=dynamic` sets it for one start.

![Each running step: park supervisor, slope term, observers, safety filter windows, the eight PIDs, the roll-away rule. The IMU feeds the slope estimator and slip detector.](diagrams/dynamic-tick.svg)

Only the `running` state uses the add-ons. Braking holds the wheels with the plain loops.

| Part | Switch in `parts` | What it does | Default |
|---|---|---|---|
| slope term | `slope_term` | adds the duty that holds the rover's weight on a slope, from the IMU's gravity estimate | on |
| steering observer | `steer_observer` | adds the duty against the load the model does not explain, on each steering loop | on |
| drive observer | `drive_observer` | the same, one observer on the mean of the drive wheels | off |
| slip detector | `slip` | checks the wheels against one rigid motion and the IMU, and holds the slope term while slipping | on |
| drive guard | `guard` | the safety filter: motor heat budget, roll-away rule, traction rule; and the park supervisor | on |
| steering guard | `steer_guard` | the same filter on the steering joints | off |

- **Safety filter.** It gives each joint a duty window from the heat budget, and a drive asked to move cannot roll back
  (the roll-away rule, applied after the PID). The PID clamps to the window, so its anti windup sees it. The traction rule is
  off for the drives: its ground speed comes from the IMU.
- **Park supervisor.** When a parked hold overheats, it raises an alarm and, with `retrace` on and when it is safe, retraces
  the path just driven downhill until the load drops. The alarm stays until a drive command arrives.
- **Slope estimator.** Gravity from the gyro (fast, drifts) corrected by the accelerometer, which stops correcting while the
  wheels slip or the rover accelerates hard.
- **Observers.** An extended state observer beside each PID. It holds its output while parked on target.

It publishes `mobility/guard` (the alarm and its reason), `mobility/slip` and `mobility/slope`. The values per joint are on
`mobility/diagnostics` and in each wheel's row of `mobility/health`.

## Values that are estimates

The steering motor ratings (`i_cont` 2.5 A, `i_peak` 7.5 A) and the thermal time constants are estimates, which is why the
steering guard is off. The real rover stays on `classic` until the bench signs off the values marked "estimate" in
`dynamic.yaml`. How each value follows from the motors and what to measure: [drive_parameters](../hardware/drive_parameters.md).

Code: `src/controls/mobility/rover_drive_control/rover_drive_control/dynamic/` (`load/`, `safety/`, `slip/`, `node/`).
