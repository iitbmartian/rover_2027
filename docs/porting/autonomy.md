# Port plan: autonomy (rover_ekf, rover_slam, rover_nav2)

Status: approved by Ram Singhal on 2026-11-29, with the recommended answers to the four questions

## Summary

State estimation, SLAM and navigation for the simulated rover, and the launch files that start them.
The old stack works in simulation: three runs each reached a goal 2.4 m ahead, 0.11 m from the target, with
the estimate within 0.02 m of the truth. It has a serious fault in state estimation (lost wheel data keeps
reporting motion), two packages that depend on the simulator, parameters written into Python, and no tests.
There is no working path for the real rover.

## Before and after

| Package | Holds after the port |
|---|---|
| `autonomy/rover_ekf` | wheel odometry and IMU nodes with their maths in plain modules, filter settings, `ekf.launch.py` |
| `autonomy/rover_slam` | RTAB-Map settings in YAML, `slam.launch.py` |
| `autonomy/rover_nav2` | Nav2 settings, behavior trees, `navigation.launch.py` |
| `bringup/rover_bringup` | the port added `pipeline.launch.py` (simulator, estimation, SLAM, depth cloud, navigation). It is gone: `sim.launch.py` starts the simulator, and the other parts start by hand, as [rover_nav2](../../src/autonomy/rover_nav2/README.md#autonomy-in-gazebo) lists |
| `simulation/rover_gazebo` | also `gt_odom_tf`, the ground truth transform used for debugging |

Node, topic and frame names stay.

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | EKF logic into plain modules, thin nodes | nothing is testable today | low | compared with recorded outputs |
| S2 | Each package gets its own launch file. `pipeline.launch.py` included them and `sim.launch.py`, and was removed later; a person starts each part | structure rules, one copy of each | medium: launch argument scoping | same node set as old, end to end run |
| S3 | RTAB-Map and depth cloud values from Python into YAML | parameters belong in files | medium: a mistyped value is silently ignored | parameters of every node dumped and compared with old |
| S4 | Wheel geometry from `rover_description` through `rover_drive_kinematics`, which gains joint names | autonomy may not depend on simulation | medium: shared package | kinematics and gazebo tests |
| S5 | `gt_odom_tf` to `rover_gazebo` | only useful in simulation | low | node tests |
| S6 | `use_sim_time` as a launch argument everywhere | fixed to true in code today | low | parameter dump |
| S7 | `contract.yaml`, relative topic names, `rover_msgs`, shared runner and parameter guard | repo rules | low | contract tests |
| S8 | `rover sim --autonomy` started the pipeline (removed later, the parts start by hand), the goal check becomes a sim test | nobody can start or check it easily | low | passes against the baseline |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | One copy of the wheel to station map, geometry values and noise settings | repeated up to three times | low | effective parameters equal |
| C2 | Remove settings that are silently ignored (one smoother key, several RTAB-Map keys), rename one misspelt docking key | they do nothing | none | no unknown parameters |
| C3 | Fix package dependencies, wrong comments (one about when the collision monitor stops the rover), stale documents, a dead RViz display | wrong or stale | none | review |

### Behavior

Everything the rover would do differently. The first eight were reproduced by running the old nodes.

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | The body velocity is published only for new wheel data, and an error goes to `/diagnostics` when wheel data stops | it repeats the last speed for ever, and the filter keeps reporting motion | consumers see a gap | lost input test |
| B2 | Non-finite or negative noise mode values are refused | NaN becomes 2.0 m/s on that wheel | none | fault test |
| B3 | A clock that jumps back does not silence the wheel splitter | nothing is published until time catches up | none | fault test |
| B4 | `use_imu` and `use_gps` accept `True` and `1` | the filter ignores them, while the GPS node still starts | a run passing `True` now really fuses | launch test |
| B5 | An IMU that reports no orientation stays marked as such | it is turned into a trusted value | none in simulation | unit test |
| B6 | Bad parameters are refused at start with their name | crashes, or is accepted silently | none | fault test |
| B7 | `gt_odom_tf` drops non-finite poses and exits cleanly on SIGTERM | sends them to TF, exits with an error | none | fault test |
| B8 | Interrupted nodes exit without a traceback | exit with an error | none | process test |
| B9 | The pipeline sets the steering mode to `ackermann` when navigation starts | in explicit mode navigation's turn command sweeps the wheels instead of turning (read from the code) | a mode chosen before navigation is overridden | launch test |
| B10 | The pipeline warns when teleop runs with navigation | both publish `cmd_vel`, and teleop bypasses the collision monitor | none | log check |

B1 does not stop the filter itself from predicting on: with no input at all its speed drifts up. The error on
`/diagnostics` is the signal. Stopping the rover stays with the node that commands the wheels.

## Removed

| What | It did | Why it can go |
|---|---|---|
| nodes `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr`, `wheel_splitter` and `ekf_rover.yaml` | wheel odometry from `Float64` wheel rates, for another rover | no launch starts them, their joint names do not exist here (question 1) |
| the odometry half of `covariance_relay`, topic `/odom_relay` | copied ground truth with new covariances | nothing reads it |
| the ignored settings of C2 | nothing | ignored |
| `rover_sim.launch.py`, `suspension` argument | started the simulator | replaced by `sim.launch.py`, `mimic` already removed |
| launch name `ekf_rover_gazebo.launch.py` | estimation launch | renamed `ekf.launch.py` |
| history sections of the SLAM and Nav2 documents, generated lint tests | history | replaced by real tests |

No other node, mode, argument or setting is removed.

## Stays the same

Filter settings and its three overlays, both wheel noise sets, noise mode, GPS fusion, the four odometry
sources, localization, dense map, all Nav2 values and both parameter files, both behavior trees, the 8 and
15 second start delays, deletion of the SLAM database at start.

## Not doing

Found, but they change tuning or need the real rover, so they are follow ups:

- Nav2 reads ground truth speed in simulation, so the estimate is never tested with navigation.
- The collision monitor uses the lidar only, and below about 0.5 m height it is blind at 0.6 to 0.9 m ahead.
- Nav2 allows more acceleration than the drive delivers.
- The real rover Nav2 file assumes skid steer and has no sensor or transform source. Ported unchanged, untested.
- The real rover publishes no `joint_states`, so the wheel odometry needs a conversion from CAN.
- A `cmd_vel` multiplexer, the `namespace` argument (it has never worked), double fused wheel data.
- Anything on hardware. GPS stays untested.

## Questions

1. Is `/wheel_<name>/encoder` used or planned anywhere, for example by an encoder board? Recommended: no, remove
   the old chain.
2. When wheel data stops, is an error on `/diagnostics` enough for now (B1)? Recommended: yes.
3. May the pipeline force `ackermann` when navigation starts (B9)? Recommended: yes.
4. The SLAM database is deleted at every start. Keep that default? Recommended: keep, and say so in the README.

## Result

| ID | State | Evidence |
|---|---|---|
| S1, S4, S6, S7 | done | unit, node, contract and parameter tests; recorded EKF outputs differ only where a B item says so |
| S2 | done | pipeline wiring tests, end to end run. `sim_stack.launch.py` of the simulator tests now starts the same parts |
| S3 | done | the same nodes and declared parameters as before for every odometry source and localization |
| S5 | done | node tests |
| S8 | done | goal check in `rover_tests`, sim test; the sim test starts the parts with `sim_stack.launch.py` |
| C1 to C3 | done | the Nav2 files differ from the old ones only by the two ignored keys; the behavior trees are identical |
| B1 to B8 | done | a fault or process test for each |
| B9 | done | the last manual step calls `mobility/set_steer_mode` with `ackermann`; `sim_stack.launch.py` does the same |
| B10 | gone | the warning lived in `pipeline.launch.py`, which was removed. Teleop and navigation both publish `cmd_vel_*` into `twist_mux`, which gives teleop priority |
| Removed | done | as listed |

End to end in the simulator, three runs each, a goal 2.4 m ahead:

| | reached | from the target | sim time | largest filter error |
|---|---|---|---|---|
| old | 3 of 3 | 0.108 to 0.117 m | 11.1 to 11.2 s | 0.019 m |
| port | 3 of 3 | 0.112 to 0.119 m | 11.1 to 11.3 s | 0.019 m |

Added beyond the list, to be confirmed in review:

- `rtabmap_viz` was also given settings it never declares; they are removed under C2.
- B1 also reports an error whenever no body velocity comes out although messages arrive (a value that is not
  finite, a frozen stamp, a stopped clock).
- `slam.launch.py` still starts `gt_odom_tf` from `rover_gazebo` for `odom_source:=ground_truth`, so
  `rover_slam` relies on a simulation package it does not declare. Behavior is as before.

Open: `gt_odom_tf` drops non-finite poses but not an all zero rotation. Nothing was run on hardware, GPS was not
run with real fixes, RViz and the map quality were not looked at, localization against a saved database and the
visual and lidar odometry sources were not driven. The follow ups under Not doing stand.
