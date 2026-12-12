# Autotune

A bounded, model based tuner for the eight loops. It runs in place of `swerve_kinematics`, so it is the only publisher of the
wheel setpoints, while `wheel_controller` keeps running the loops and all its safety logic.

```bash
ros2 launch rover_bringup mobility.launch.py autotune:=true
```

![Phases of a run: wait, precheck, excite, fit, settle, applying, and the abort path.](diagrams/autotune.svg)

| Phase | What happens |
|---|---|
| `wait` | fresh feedback on all eight joints and the drive running, at most `wait_timeout` (30 s) |
| `precheck` | held still for `precheck_time` (2 s): the noise of every joint |
| `excite` | steps of several sizes for the drive loops first, steering held at 0, then the steering loops |
| `fit` | a model (gain, lag, delay) per joint, in a background thread while zero setpoints keep flowing |
| `settle` | half a second parked before a baseline or verification move |
| `applying` | the new gains set on `wheel_controller`, verified on the rover, or rolled back if worse |

Gains come from SIMC rules and are checked on the model before they are applied. A wheel whose gain, lag or delay is
`consistency_tol` (0.3) away from the median of the four is refused.

These abort the run: a brake, a drive state other than `running`, stale feedback, a tracking error or
saturation beyond the limits, and the time cap (`max_duration`, 90 s). An abort asks the `brake` node for the brake (every motor's effort cut), sends zero setpoints, rolls back what was
applied and ends the run with code 1.

**One wheel.** `wheels: [br]` (or `ros2 run ... --ros-args -p wheels:=[br]`) tunes only the listed wheels, for a bench with one
wheel connected. Only their joints must have fresh feedback, the others get zero setpoints, and the wheel-to-wheel
consistency check (needs three wheels) is skipped. The gains found are those of that wheel on that bench, not for the rover.

The run ends after one pass, with a report and a candidate gain file in `output_dir` (`~/.ros/mobility_autotune`).
With `apply: false` it identifies and reports only and leaves the gains alone. `real_drive.yaml` sets `apply: false` and smaller
drive amplitudes until a bench session signs it off.

Settings: `configs/mobility/nodes/autotune.yaml`. Code: `src/controls/mobility/rover_drive_control/rover_drive_control/tuning/`.
