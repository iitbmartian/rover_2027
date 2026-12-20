# Port plan: rover_unity (ROS side)

Status: approved on 2026-12-01, with the decisions listed under Changes, Removed and Not doing.

## Summary

The Unity simulation drives the rover through the same drive stack as the other targets. This plan covers the ROS
side only: an adapter for Unity's joint states, the endpoint Unity connects to, the settings file and the launch
argument `domain:=unity` of `joints.launch.py`, which `sim.launch.py sim:=unity` starts. The Unity project (scene, rover, C# bridge) comes in a separate stage.

Three ways to drive it exist and all stay: `setpoint` (the wheel loops run inside Unity's physics step, needed
because Unity handles ROS messages once per rendered frame, about 10 per second in the editor), `effort` (loops in
ROS, as on every other target) and `twist` (Unity's own servos follow `cmd_vel`). Two things were missing for
safety: the brake only cut the effort in `setpoint` mode instead of holding the wheels, and `twist` mode ignored
the brake. Small port, about 400 lines of code and tests.

## Before and after

Before: the adapter, endpoint and settings live in the old mobility code, with torque output, joint maps and a
lockstep mode with a link emulator, next to the old drive stack.

After:

| Where | Holds |
|---|---|
| `simulation/rover_unity` | `unity_adapter` on the shared adapter, endpoint, `config/unity.yaml`, `launch/endpoint.launch.py`, `contract.yaml` |
| `bringup/rover_bringup` | `joints.launch.py domain:=unity` (first a domain of `mobility.launch.py`), `sim.launch.py sim:=unity`, `unity_control:=setpoint\|effort\|twist` |
| `controls/mobility/rover_drive_control` | `wheel_controller` remote mode that holds the wheels on a brake |
| `deps/third_party.repos` | ROS-TCP-Endpoint at a tag |

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | Adapter built on `rover_drive_io.AdapterNode`: feedback source `unity`, effort array through `duty()` | one adapter shape for every target | low | adapter tests with a fake Unity |
| S2 | Settings in `config/unity.yaml`, every adapter parameter listed, topic names relative | values in YAML, one file per target | low | every key declared, file repeats code defaults |
| S3 | Endpoint with Nagle off as a plain node, third party import inside `main`, started by `endpoint.launch.py` | Nagle and delayed ACK cost about 38 ms per exchange | low | patch test with a fake connection, port check |
| S4 | `domain:=unity` is one `DOMAINS` line plus `unity_control` (in `joints.launch.py` now); setpoint mode sets `remote: true` on `wheel_controller` and `publish_effort: false` on the adapter | same launch for every target | low | launch tests, launch test with a fake Unity process |
| S5 | ROS-TCP-Endpoint pinned to tag ROS2v0.7.0 in `deps/third_party.repos` | upstream code stays out of `src/` | low | `vcs import` by hand |
| S6 | `contract.yaml`, README, targets doc, root README row | per the structure rules | none | contract test |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | Drop torque output mode, the motor model, `drive_motor`, `steer_motor`, `output_mode` and the joint name maps | Unity only reads normalized efforts and applies its own motor model; names and signs are already the stack's | none | settings file test |
| C2 | Check `command_order` lists each wheel once, check ranges with the shared guards | bad values are refused by name | none | parameter tests |
| C3 | `wheel_controller` remote mode: the enable stays true while braking | the brake must hold the wheels, remote mode only cut the effort | low | remote tests, fake Unity brake test |
| C4 | Drop the dummy `rover_ekf` package that came with the Unity workspace | placeholder publishers, name clashes with ours | none | none |

### Behavior

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | Brake in Unity setpoint mode holds the wheels still. With feedback lost or disarmed the effort is cut, as on the other targets | the brake must hold the wheels | changes behavior, needs the matching Unity change | fake Unity: wheels reach zero speed with the enable true |
| B2 | Brake in twist mode stops the rover (Unity side, needs the brake subscription in the C# bridge) | twist mode ignored it | changes behavior | by hand in Unity, not testable here |
| B3 | A not finite effort from ROS gives zero effort, not the previous one | same rule as every adapter | none | adapter test |

## Removed

| What | It did | Why it can go |
|---|---|---|
| Torque output mode and motor parameters of the adapter | sent N m from a DC motor model | Unity never used it, C# only reads normalized efforts |
| Auto tuner support | tuning gains online | decided: not ported |
| Dummy `rover_ekf` | placeholder publishers | decided: dropped |

No mode, node or tool that works is removed.

## Stays the same

- The three control modes `setpoint` (default), `effort` and `twist`.
- The C# copy of the PID for `setpoint` mode, kept on purpose, with a parity test against the Python PID.
- Gains for Unity (steering kp 5.5), the topics `unity/joint_states` and `unity/effort_cmd`, the 8 value effort
  order (steering fl fr bl br, then drive).
- Setpoint mode applies the same shaping (`deadband`, `max_duty`, `effort_timeout`, `start_effort`, `stop_effort`)
  from the MobilityBridge inspector fields, which Tools/Parity checks against `unity.yaml`.

## Not doing

- Lockstep (Unity steps physics only when ROS answers, ROS owns `/clock`) and the link emulator: a later stage,
  they were not trivial to carry over with checks.
- Lidar in Unity. Navigation and SLAM need it, so they will not run on Unity yet.
- Unity sensor topics on the Gazebo names (odometry, IMU, clock, camera names and frames).
- The Unity side changes (brake in `twist` mode, brake in `setpoint` mode not cutting effort). The PID parity
  tool is in the Unity project (`Tools/Parity`).
- Auto tuner. Licences of third party art in the Unity project are noted for later.

## Questions

None.

## Result

| ID | State | Evidence |
|---|---|---|
| S1 to S6 | done | `src/tests/{unit,ros2}/simulation/rover_unity`: adapter, contract and parameters, endpoint, launch |
| C1 to C4 | done | settings file test; `wheel_controller` remote tests |
| B1 (ROS side), B3 | done | fake Unity (`fake_unity.py`): the wheels reach zero speed with the enable true; a not finite effort gives zero |
| B1, B2 (Unity side) | not checked here | need the Unity editor: brake in `setpoint` and `twist` mode |

All of this ran against a fake Unity process, not the Unity editor. The C# PID copy has a parity tool,
`project/Tools/Parity/parity.py`, which compiles `MobilityPid.cs` and compares it with the Python PID. Untested
without Unity: frame rate behavior, the endpoint patch against the real upstream server.
