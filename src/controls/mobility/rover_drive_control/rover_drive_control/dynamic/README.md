# dynamic

The dynamic control mode: add-ons around the eight loops of `wheel_controller`. No ROS node of its own; `node/` is the only part
that touches ROS and runs inside `wheel_controller`. Part of [rover_drive_control](../../README.md). The behaviour is in
[dynamic-mode](../../../../../../docs/mobility/dynamic-mode.md) and
[park-retreat-and-guard](../../../../../../docs/mobility/park-retreat-and-guard.md).

```
dynamic/
  dynamic_loops.py       one tick: park supervisor, slope term, observers, guard window, loops
  dynamic_settings.py    every key of dynamic.yaml as dataclasses, the range checks
  terrain.py             IMU and wheels to slope, slope duty and slip
  load/                  slope estimate and term, calibration, disturbance observer
  slip/                  slip detector, IMU reference, debounce
  safety/                guard, motor heat, park supervisor and retrace, driven path
    rules/               roll-away, traction, progress report, current sensing, per joint state
  node/                  ROS side: subscriptions, messages, IMU frame
```

| Folder | Files | Job |
|---|---|---|
| `load/` | `slope_estimator.py`, `slope_term.py`, `slope_calibrator.py`, `disturbance_observer.py`, `vector3.py` | gravity direction, the duty that holds the rover on a slope, its parked calibration, the observer duty against load |
| `slip/` | `slip_detector.py`, `imu_reference.py`, `debounce.py` | slip of each wheel and of the rover, the `stuck` flag |
| `safety/` | `cbf_filter.py`, `cbf_settings.py`, `motor_heat.py`, `park_supervisor.py`, `park_retrace.py`, `driven_path.py` | duty windows from motor heat, the alarm and the retreat |
| `safety/rules/` | `rollaway_rule.py`, `traction_rule.py`, `progress_report.py`, `current_sensing.py`, `cbf_joint.py` | one rule or one report each |
| `node/` | `dynamic_mode.py`, `dynamic_reports.py`, `imu_frame.py` | builds the parts from the settings, takes the IMU and the currents, publishes the reports |

| Topic | Direction | Type |
|---|---|---|
| `imu/data` | in | `sensor_msgs/Imu` |
| `mobility/wheel_feedback` | in (the currents) | `rover_msgs/WheelFeedback` |
| `mobility/guard` | out | `rover_msgs/DriveGuard` |
| `mobility/slip` | out | `rover_msgs/DriveSlip` |
| `mobility/slope` | out | `rover_msgs/SlopeEstimate` |

Parameters: `configs/mobility/nodes/dynamic.yaml`, read in both modes and used in `dynamic` only. `DynamicLoops.reset()` runs when
`wheel_controller` enters `running` or a braking state: it also resets the park supervisor, so no retreat survives an e-stop.

Test: `src/tests/unit/controls/mobility/rover_drive_control` (`test_dynamic_load.py`, `test_dynamic_slip.py`,
`test_dynamic_terrain.py`, `test_dynamic_safety.py`, `test_dynamic_loops.py`, `test_park_reset.py`) and
`src/tests/ros2/controls/mobility/rover_drive_control/test_dynamic_mode.py`. Offline: `src/tests/tools/drive_harness/guard_batch.py`.
