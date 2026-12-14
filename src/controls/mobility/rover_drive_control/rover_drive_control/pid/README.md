# pid

One wheel loop: the PID with feedforward, its gains and its options. No ROS node. Part of [rover_drive_control](../../README.md).

| File | Holds |
|---|---|
| `pid.py` | `Pid`: the loop, its integrator, derivative filter and last output; `set_gains` changes gains without a jump of the output |
| `pid_gains.py` | `PidGains`: the gains and limits of one loop, and the check that refuses a negative or non-finite gain |
| `gain_parameters.py` | reads the groups `steer`, `drive` and per joint from a node's parameters; refuses or follows a later change |
| `reference_filter.py` | the 2-DOF reference: the setpoint delayed by `ref_delay`, then a first order lag of `ref_tau` |
| `smith_predictor.py` | a Smith predictor for a speed loop behind a known delay |

The output is an effort `u` in `[-out_limit, out_limit]`: a PWM duty on the real rover.
`u = kv*sp + ks*sign(sp) + kr*d(sp)/dt + u_add + F + kp*e + I - kd*d(measurement)/dt`.
The integrator only grows while that does not push a saturated output further, is clamped to `i_limit`, and to `hold_i_limit` near a
zero setpoint. The options are off at their defaults, where the loop is exactly the one above:

| Option | Keys | Job |
|---|---|---|
| 2-DOF reference | `ref_delay`, `ref_tau` | the error is taken from the reference the feedforward alone should follow |
| Friction push | `kf`, `kf_band` | `kf` towards the target while the error is outside the band |
| Smith predictor | `sp_k`, `sp_tau`, `sp_delay` | a delay free model of the loop corrects the measurement |
| `u_add` | argument of `update` | a duty from outside: the dynamic mode's slope and observer terms |
| `u_lim` | argument of `update` | a duty window inside the output limit; the clamp, the saturated flag and the anti windup use it |

Parameters: groups `steer` and `drive` of `configs/mobility/nodes/loops.yaml`
([parameters](../../../../../../docs/mobility/parameters.md#loopsyaml-wheel_controller)). Unity keeps a line for line copy in
`MobilityPid.cs`, which `src/simulation/rover_unity/project/Tools/Parity/parity.py` checks.

Test: `src/tests/unit/controls/mobility/rover_drive_control` (`test_pid_and_controller.py`, `test_pid_options.py`).
