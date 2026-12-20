# The arm in the same shape as mobility

How [mobility](mobility.md) is built, mapped onto the arm. Parts marked **proposed** do not exist yet.

## The arm today

```text
arm/jog -> arm_joint_control -> arm/motor_command -> arm_boards -> hw/<b>/controls_command -> mux -> board
```

- `arm_joint_control` turns the stick into a speed for each axis, adds ramps, and mixes the wrist into two motors.
- `arm_boards` sits in `src/controls/arm` but does joint-side work: motor map, signs, gear ratios, zero offsets and the
  ODrive start sequence.
- There are **no joint states**. The arm is driven open loop, and nothing knows its angles.
- There is no arm in the simulators.

| Joint | Board | Motor command | Position sensor today |
|---|---|---|---|
| base | `base`, STM32 | duty | quadrature encoder, limit switches |
| shoulder | `shoulder`, ODrive | velocity | the ODrive's encoder, not in `OdriveBoardState` yet |
| elbow | `elbow`, ODrive | velocity | the ODrive's encoder, not in `OdriveBoardState` yet |
| wrist pitch and roll | `wrist`, STM32, two motors mixed | duty | one quadrature encoder per motor |
| gripper | `gripper`, STM32, motor and servo | duty and servo position | quadrature encoder |

The quadrature encoders count from zero at every start. Unlike the steering, no magnet gives the arm's true angle, so
**the arm has to find its zero after each start**. This is the main difference from mobility.

## The arm after the change (proposed)

```text
CONTROLS   src/controls/arm
             arm_joint_control   stick, or an IK target, to a command for each joint
             arm_ik              an IK target to joint commands
                |  arm/joint_cmd               ^  arm/joint_states
                v                              |
JOINTS     arm_joints  in src/hardware/joints/rover_joints/arm/     (real rover)
           an arm adapter in rover_gazebo and rover_unity           (simulators)
                |  hw/<b>/controls_command     ^  hw/<b>/state
                v                              |
BOARDS     <b>_command_mux, <b>_board          already there, no change
```

| Mobility | Arm (proposed) |
|---|---|
| `mobility/effort_cmd` | `arm/joint_cmd` |
| `mobility/joint_states`, `mobility/joint_health` | `arm/joint_states`, `arm/joint_health` |
| `rover_joints/wheels/`, node `wheel_joints` | `rover_joints/arm/`, node `arm_joints` |
| `rover_joints/common/` | the same code, used as it is |
| `configs/joints/mobility/` | `configs/joints/arm/` with `arm.yaml` and `calibration/` |
| `configs/mobility/` | `configs/arm/`: speeds, ramps and modes only |

**What moves**

| From | To |
|---|---|
| `arm_boards`: motor map, signs, zero lock | `rover_joints/arm/` |
| `odrive_axis.py`: gear ratio, offset, start sequence | `rover_joints/arm/odrive/` |
| the wrist mix (pitch and roll to two motors) | `rover_joints/arm/`, because it is gearing. Controls and simulators then only see pitch and roll |
| `configs/arm/boards.yaml` | `configs/joints/arm/arm.yaml` |
| `arm_joint_control`, modes, ramps, IK | stay in `src/controls/arm` |

**What can be reused, and what needs work**

- `rover_joints/common/` is ready: unwrap, board clock, data age, board gate and send pacing know nothing about wheels.
- The publishing rule, the reasons and `EffortIntake` are general ideas, but they live in `rover_drive_joints` and
  `rover_drive_adapter_kit`, which are written for the eight wheel joints. They need the joint list and the list of
  required joints as inputs before the arm can use them.
- The calibration fits for signs and counts per turn can be reused. The magnet and play fits do not apply.

## A good order of work (proposed)

1. Put the ODrive position and velocity back into `OdriveBoardState`. This needs no STM32 flash.
2. Build `arm_joints` that only reads: `arm/joint_states` and `arm/joint_health`. Nothing moves differently yet.
3. Add homing, and check the angles by hand against the real arm.
4. Move `arm_boards` into `arm_joints`, so commands and readings share one node.
5. Add arm adapters to Gazebo and Unity with the same two topics.
6. Add position control and limits, then IK, on top of `arm/joint_states`.

## To decide before starting

1. **Command type.** The shoulder and elbow take a velocity, the other motors a duty. Suggested: `arm/joint_cmd` is a
   `JointState` with `velocity` in rad/s for every joint. `arm_joints` passes it to the ODrives and runs a small speed
   loop for the STM32 motors.
2. **Homing.** Drive to a limit switch, line the arm up by hand and press a button, or add absolute sensors. The wrist
   and gripper boards have no limit switch listed.
3. **Which joints stop the arm when they are missing.** Suggested: base, shoulder, elbow and both wrist joints must be
   fresh. The gripper may be missing.
4. **Holding still.** When data is lost the wheels get zero effort. An arm can fall under its own weight, so the
   shoulder and elbow probably have to hold their position instead.
5. **Gripper servo.** It reports no position, so its joint state would be the last value sent.
