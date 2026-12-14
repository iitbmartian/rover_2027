# tuning

The PID auto tuner. Part of [rover_drive_control](../../README.md). The behaviour, the aborts and every parameter are in
[auto-tuner](../../../../../../docs/mobility/auto-tuner.md).

| Node | File | Job |
|---|---|---|
| `autotune` | `autotune_node.py` | publishes the excitation setpoints, logs the samples, sets gains through `wheel_controller`, writes the report, then exits |

```
tuning/
  autotune_node.py       the node: topics, timer, parameter client
  run/                   one run, phase by phase
  model/                 excitation programs, the fitted plant, system identification
  gate/                  SIMC rules, the candidate ladder, the checks a candidate must pass
  checks/                loop margins, closed loop simulation, move metrics
```

| Folder | Files | Job |
|---|---|---|
| `run/` | `tuning_run.py`, `run_apply.py`, `fit_job.py`, `verify_judge.py`, `run_report.py`, `run_options.py`, `sample_log.py`, `controller_gains.py` | the phases and aborts, applying and rolling back, the fits, the verification verdict, the report files, the gain parameters of `wheel_controller` |
| `model/` | `excitation.py`, `plant_model.py`, `system_id.py`, `signals.py`, `slope_gain.py` | setpoint programs, the first order lag with delay, the output error fit, a rough `k_slope` |
| `gate/` | `simc_rules.py`, `loop_tuner.py`, `gain_gate.py`, `observer_gate.py`, `tune_settings.py` | gains from a model, the stiff to gentle ladder, the limits, whether the steering observer may be offered |
| `checks/` | `loop_margins.py`, `closed_loop.py`, `move_metrics.py` | peak sensitivity of the sampled loop, the real `Pid` against the model with saturation and friction, overshoot and hunting |

| Topic | Direction | Type |
|---|---|---|
| `mobility/wheel_setpoints` | out | `sensor_msgs/JointState` |
| `mobility/autotune/status` | out | `rover_msgs/AutotuneStatus` |
| `mobility/wheel_feedback`, `mobility/effort_cmd` | in | `WheelFeedback`, `JointState` |
| `mobility/state`, `safety/estop` | in | `DriveState`, `Bool` |

Parameters: `configs/mobility/nodes/autotune.yaml` and the `autotune` block of a target's file. Outputs go to `output_dir`
(default `~/.ros/mobility_autotune`): `autotune_<domain>_<time>.json`, `.npz` and a candidate gains `.yaml`. The node needs numpy
and scipy and starts through `scripts/autotune` or `mobility.launch.py autotune:=true`.

Test: `src/tests/unit/controls/mobility/rover_drive_control/test_tuning.py`,
`src/tests/ros2/controls/mobility/rover_drive_control/test_autotune_node.py`. Offline: `src/tests/tools/drive_harness/tuner_batch.py`.
