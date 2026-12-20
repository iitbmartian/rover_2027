# Port plan: arm, shoulder and elbow

Status: built, stage 4 open. Approved by Ritvik Nainawatee on 2026-12-20

## Summary

The shoulder and the elbow get joint states, position control and IK, in the [shape of mobility](../structure/arm.md).
The IK maths, the trajectory timing and the fault rules come from an existing arm stack. Its CAN, brake
and browser layers are replaced by the board nodes, the command mux and the Parameters screen. The base, wrist and
gripper keep their present path. The work has four stages, each tested by a person before the next one moves hardware.

## Before and after

```text
today   arm/jog -> arm_joint_control -> arm/motor_command -> arm_boards -> hw/<b>/controls_command

after   arm/jog ------+
        arm/move -> arm_ik -> arm/joint_targets -> arm_joint_control -> arm/joint_cmd -> arm_joints -> mux -> ODrive
        arm/run_joint +            ^                     ^                                   |
                                   +--- arm/joint_states +-----------------------------------+
```

| Use | Path | Works without a zero |
|---|---|---|
| stick (`joint` mode) | `arm/jog`, a speed for each joint | yes |
| autonomous (`ik` mode) | `arm/move`, a tool position | no |
| one joint, for tuning | `arm/run_joint`, a speed or an angle for a time | speed only |
| raw motor | `rover bench shoulder`, as today, above the controls in the mux | yes |

## Skeleton

```text
Nouns   ArmModel, Trajectory, JointTarget, OdriveAxis, AxisGains, JointZero

Files
  + src/description/mrt_arm_description/          URDF, meshes, RViz launch; gains tool_link
  ~ src/interfaces/rover_msgs/
      ~ msg/OdriveBoardState      + position_estimate  + velocity_estimate  + estimate_stamp
      ~ msg/OdriveBoardCommand    + input_position  + velocity_feedforward  + pos_gain  + vel_gain
                                  + vel_integrator_gain  + velocity_limit  + current_limit  + clear_errors
      + action/ArmMove            tool position, speed, straight
      + action/ArmJointRun        joint, speed or angle, seconds
      + srv/ArmSetZero            joint, angle it stands at
  ~ src/hardware/can/rover_can_boards/            ODrive fields, stop of the mux in position mode
  ~ src/hardware/joints/rover_joints/
      + rover_joints/arm/arm_joints_node.py       ArmJointsNode
      + rover_joints/arm/arm_parameters.py        ArmJointsTable (live and restart values)
      + rover_joints/arm/joint_zero.py            JointZero
      + rover_joints/arm/odrive/odrive_axis.py    OdriveAxis, moved from rover_arm_control
      + rover_joints/arm/odrive/axis_gains.py     AxisGains (dataclass), GainSender
      + launch/arm_joints.launch.py
  ~ src/controls/arm/rover_arm_kinematics/
      + rover_arm_kinematics/model/arm_model.py   ArmModel (placo, reads the URDF)
      + rover_arm_kinematics/path/arm_planner.py  ArmPlanner
      + rover_arm_kinematics/path/trajectory.py   Trajectory
  ~ src/controls/arm/rover_arm_control/
      ~ ik/arm_ik_node.py          ArmIkNode, a stub today
      + ik/ik_parameters.py        IkParameterTable
      ~ joint/arm_joint_control_node.py
      + joint/joint_run.py         JointRun
      ~ boards/arm_boards_node.py  loses the two ODrive axes
  + src/simulation/rover_gazebo/rover_gazebo/arm/arm_adapter_node.py
  + src/tests/support/rover_fakes/rover_fakes/arm/fake_odrive.py

ROS
  + node arm_joints (rover_joints)
      sub  arm/joint_cmd     sensor_msgs/JointState          hw/<b>/state, hw/<b>/health, safety/brake
      pub  arm/joint_states  sensor_msgs/JointState          names of the URDF, rad and rad/s
      pub  arm/joint_health  diagnostic_msgs/DiagnosticArray
      pub  hw/<b>/controls_command                           OdriveBoardCommand
      srv  arm/set_zero      ArmSetZero
  ~ node arm_ik (rover_arm_control)
      sub  arm/joint_states    pub arm/joint_targets         action arm/move   ArmMove
  ~ node arm_joint_control
      sub  arm/joint_targets, arm/joint_states    pub arm/joint_cmd    action arm/run_joint   ArmJointRun
  + node arm_state_publisher (robot_state_publisher, frame prefix arm/)

Config
  + configs/joints/arm/arm.yaml            arm_joints: gear ratios, signs, gains, limits, timeouts
  + configs/joints/arm/calibration/zero.yaml
  + configs/joints/arm/odrive/shoulder.json, elbow.json    full ODrive settings; elbow node id 7
  + configs/arm/nodes/ik.yaml              arm_ik: speeds, accelerations, tolerances, fixed wrist pitch
  ~ configs/arm/limits.yaml, boards.yaml   boards.yaml loses axes and odrive
  ~ configs/can/boards.yaml                class odrive: estimates, input_pos, gains, limits, clear_errors
  ~ tools/params/page.yaml, nodes.yaml     the Parameters screen shows arm_joints and arm_ik
```

`arm/joint_cmd` holds a position and a velocity for each joint. A NaN position asks for velocity control, a finite
one for position control with the velocity as feed forward.

### Tests

| Behaviour | Edge cases | Layer | File |
|---|---|---|---|
| a tool position gives joint angles inside the limits | out of reach, straight arm, elbow side, NaN | unit | `test_arm_model.py` |
| a move starts and ends at rest within speed and acceleration limits | zero length, start just outside a limit | unit | `test_trajectory.py` |
| turns and radians convert both ways | sign -1, missing zero, NaN estimate | unit | `test_arm_odrive_axis.py` |
| an axis in state 8 without errors is ready, with result `SUCCESS` or `BUSY` | old heartbeat, old error, restart | unit | `test_arm_odrive_axis.py` |
| a changed gain reaches the axis, and again after the ODrive restarts | NaN, negative, change while moving | unit, ros | `test_axis_gains.py`, `test_arm_joints_node.py` |
| joint states stop and health gives the reason when data is old | one joint silent, both silent | ros | `test_arm_joints_node.py` |
| position control is refused before the zero is set | ODrive restart clears the zero | ros | `test_arm_joints_node.py` |
| a move stops on the brake, lost states or a following error | each in every state of the move | ros | `test_arm_ik_node.py` |
| the whole chain follows a move on fake ODrives | brake in the middle | rostest | `test_arm_chain.py` |

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | ODrive position and velocity on `hw/<b>/state` | joint states need them | low | `test_boards_chain.py` |
| S2 | `arm_joints` owns ratios, signs, zeros and the ODrive start | controls know joints only | medium | `test_arm_joints_node.py` |
| S3 | IK and trajectories as plain classes on the URDF | one source of the arm's shape | low | `test_arm_model.py`, 500 random poses |
| S4 | gains and limits sent as CANSimple frames from `arm.yaml` | live tuning without the ODrive's Python package at run time | medium | `test_axis_gains.py`, then the arm |
| S5 | placo as a new dependency, 0.9.25 | the IK solver; pip only | medium, the team decides how to pin it | CI image |
| S6 | `frame_prefix` `arm/` | the arm and the rover model both have a `base_link` | low | TF tree |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | readiness without `procedure_result == 0` | firmware 0.6.11 reports `BUSY` in closed loop | low | `test_arm_odrive_axis.py` |
| C2 | heartbeat length compared with a capture from the arm: 6 in the config, 8 in the ODrive manual | a wrong length can hide the axis | low | `candump` by a person |
| C3 | joint limits checked on the IK result | placo's own limit freezes the prismatic base joint | low | `test_arm_model.py` |

### Behavior

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | the shoulder and elbow take positions | IK | **high**: a wrong zero or sign moves the arm the wrong way | fakes, then each joint alone at low current |
| B2 | soft joint limits once the zero is set | there are no end switches | medium | `test_arm_joints_node.py` |
| B3 | an ODrive restart clears the zero, and IK waits for a new one | the onboard encoder loses its turns | low | `test_arm_joints_node.py` |
| B4 | brake, lost commands and faults end in a stop, then `IDLE` with the mechanical brake | the arm holds without current | **high**: depends on the brakes | question 5 |
| B5 | the ODrive watchdog is on, if the brakes hold | the arm also stops when the Pi dies | medium | a person pulls the CAN plug |

## Stages

1. **Read only.** Description, S1, joint states, health, zero. RViz follows the arm moved by hand.
2. **Move one joint.** S2, S4, stick and `arm/run_joint`. Tune the gains.
3. **IK.** S3, `arm/move`, first on fakes.
4. **Gazebo.** The arm adapter with the same topics. Unity follows later.

## Removed

None from this repository. The warning that IK is not mapped goes, as IK replaces it.

## Stays the same

Base, wrist, gripper, teleop mapping, Bench, brake node and command priorities.

## Not doing

Homing of the base, the wrist in the IK, collision checks with the rover, an arm browser page, and writing to the ODrive's flash from ROS.

## Decisions

Answers of 2026-12-20.

| Subject | Answer |
|---|---|
| node ids | the code and the stored settings use shoulder 6 and elbow 7. The elbow ODrive itself is changed to 7 later, by a person. **Until then it may share id 5 with the `base` board on `can1`** |
| firmware | assume the latest on both ODrives |
| gear ratios | shoulder 100:1, elbow 50:1, confirmed |
| linkage | the forearm keeps its angle to the upper arm when only the shoulder moves, so each motor turns one URDF joint |
| brakes | fitted on both joints, working, and able to hold the arm |
| positive motor command | both motors turn inward, toward the rover |
| external encoder | not mounted. It has to be easy to add later |
| motors | HT100 pancake gimbal motors |
| ODrive settings and current limits | kept as they are. A change needs a specific request |
| supply | 24 V, one brake resistor for each ODrive |
| old code | it moved the real arm |
| computer and place | the IK runs on the Raspberry Pi, the arm sits on the front of the rover |
| at rest | closed loop for a few seconds, then `IDLE` on the brake |
| the Pi dies | the arm stops: the watchdog of both ODrives is on |
| URDF and placo | the URDF with `tool_link`, and placo, go in |
| git | code changes only, no commit and no push until asked |

## Open, for a person

- [ ] **Elbow angle limits.** The URDF has -2.0 to 2.0 rad, and they may be wrong. With both links vertical the elbow
      stands at -1.766 rad, 13 degrees from the lower limit. Measure the safe range and set
      `joints.elbow.lower` and `joints.elbow.upper` in `configs/joints/arm/arm.yaml`.
- [ ] Set the node id of the elbow ODrive to 7, and write the watchdog settings to both ODrives.
- [ ] Check the sign of each joint at low speed against the model in RViz.
- [ ] Measure where the arm sits on the rover, for the transform to the chassis.

## Result

Stages 1 to 3 are built and run on fakes. Nothing has moved the real arm yet.

| Stage | State |
|---|---|
| 1 read only, 2 one joint, 3 IK | built. `test_arm_chain.py` runs both launch files as processes on a fake arm: a move arrives, the brake ends one, and the motors stop when `arm_joints` is killed |
| 4 Gazebo | **open**: Gazebo was not installed on the computer of the port, so an adapter could not have been run. The old workspace's `mrt_arm_controllers.yaml`, which the Gazebo part of the URDF names, comes over with it. `ros2 launch rover_fakes arm.launch.py` runs the whole arm on a fake arm meanwhile |

The recorded cases of the old `arm_boards` give the same motor speeds through `arm_joints`.

### Different from the plan

| Plan | Built | Why |
|---|---|---|
| `arm_joints_node.py` with its parts | also `arm_joint.py`, `arm_links.py`, `arm_health.py` | the rules of one joint are tested without ROS |
| `ik/`, `joint/` | also `motion/` | both actions unlock, start, follow a path and settle in the same way |
| `ArmMove` | has `check_only` | asks whether a place can be reached without moving |
| a NaN position asks for velocity control | the same on `arm/joint_cmd`. On the board command a position counts while `input_velocity` is NaN | a message field cannot default to NaN |
| the IK reads the limits | `arm/joint_health` carries them | the limits have one home, and change live |
| the model from `robot_state_publisher` | also `joint_state_publisher` | the joints nobody measures need a value for the transforms |
| `timing.start_retry_period` of `arm_boards` | `timing.status_period` | only the status is left of it |
| no top speed of a joint | `max_velocity` 0.6 and 1.2 rad/s | just below the `velocity_limit` of the stored ODrive settings |
| the arm on the NUC | the processes `arm_joints` and `arm` on `pi` | the IK runs on the Raspberry Pi |

`arm/state` no longer lists the shoulder and the elbow: they are on `arm/joint_health`.

### For the first run on the arm

1. Give the elbow ODrive node id 7. With id 5 it would answer for the base board.
2. Write the stored settings, with the watchdog, to both ODrives.
3. Look at the heartbeat of an ODrive with `candump can1`. `configs/can/boards.yaml` expects 6 bytes, the ODrive manual
   says 8.
4. Arm free and clear: run one joint with `arm/run_joint` at 0.05 rad/s, and check its sign against the model in RViz.
5. Set the zeros, then an angle close to where the joint stands, then `arm/move` with `check_only` first.

The ODrives send their position 10 times a second. That is enough to watch the arm. Faster feedback needs
`encoder_msg_rate_ms` in the ODrive settings, which stay as they are until someone asks.
