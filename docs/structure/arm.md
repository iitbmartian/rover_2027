# The arm in the same shape as mobility

How the arm is built, next to [mobility](mobility.md). The shoulder and the elbow have this shape today. The base, the
wrist and the gripper do not yet: parts marked **proposed** do not exist.

## The arm today

```text
CONTROLS   src/controls/arm
             arm_joint_control   the stick, or one joint by arm/run_joint; passes the IK on
             arm_ik              arm/move: the tool to a position
                |  arm/joint_cmd               ^  arm/joint_states, arm/joint_health
                v                              |
JOINTS     arm_joints  in src/hardware/joints/rover_joints/arm/
                |  hw/<b>/controls_command     ^  hw/<b>/state, hw/<b>/health
                v                              |
BOARDS     <b>_command_mux, <b>_board
```

The other motors still go around the joints: `arm_joint_control` -> `arm/motor_command` -> `arm_boards` -> the boards.

| Mobility | Arm |
|---|---|
| `mobility/effort_cmd` | `arm/joint_cmd` (a speed, or an angle with its speed) |
| `mobility/joint_states`, `mobility/joint_health` | `arm/joint_states`, `arm/joint_health` |
| `rover_joints/wheels/`, node `wheel_joints` | `rover_joints/arm/`, node `arm_joints` |
| `configs/joints/mobility/` | `configs/joints/arm/` |
| `configs/mobility/` | `configs/arm/`: speeds, ramps and modes |
| `mobility.launch.py` | `arm_nodes.launch.py` of `rover_arm_control` |
| `rover_description` | `mrt_arm_description`: the URDF that the IK and the model on `arm/robot_description` use |
| mock: `mock.launch.py` | `arm.launch.py` of `rover_fakes`: the whole arm on fake ODrives |

| Joint | Board | Motor command | Position sensor | Joint state |
|---|---|---|---|---|
| shoulder, elbow | one ODrive each | angle or speed | the ODrive's encoder, on the motor | yes |
| base | `base`, STM32 | duty | quadrature encoder, limit switches | no |
| wrist pitch and roll | `wrist`, STM32, two motors mixed | duty | one quadrature encoder per motor | no |
| gripper | `gripper`, STM32, motor and servo | duty and servo position | quadrature encoder | no |

Unlike the steering, no magnet gives the arm's true angle, so **a person sets the zero after each start**
(`arm/set_zero`). An encoder on the joint would end this; the settings for one are there.

## Who decides what

| Question | Answered by |
|---|---|
| where the tool goes, how fast, and whether it can get there | `arm_ik`, `configs/arm/nodes/ik.yaml` |
| who moves the arm: the stick, a run, or the IK | `arm_mode` and `arm_joint_control` |
| gears, signs, angle limits, gains, when the motor lets go | `arm_joints`, `configs/joints/arm/arm.yaml` |
| the controls or a person at the Bench, and the brake | the command mux of each board |

The IK takes the angle limits from `arm/joint_health`, so they have one home.

## What stops the arm

| Event | What happens |
|---|---|
| the brake | `arm_joints` and the command mux send speed 0. A run or a move ends. Nothing starts again by itself |
| the controls stop | `arm_joints` counts a command older than `command_timeout` (0.5 s) as let go |
| a joint is not heard, has an error or does not follow | that joint stops, and the move ends for both |
| `arm_joints` or the computer stops | the watchdog of each ODrive ends closed loop after 0.5 s, once a person has written it to both |
| at rest for `hold_time` (3 s) | the ODrive goes idle and the mechanical brakes hold the arm |

## Next (proposed)

1. An arm adapter in Gazebo and Unity with the same three topics. No simulator has the arm yet.
2. The base, the wrist and the gripper in `arm_joints`, with the motor map of `arm_boards` and the wrist mix, which is
   gearing. Controls then only see joints, and `arm_boards` goes.
3. The wrist in the IK, once its angles are known.

To decide before step 2: how the STM32 motors follow a speed, how they find their zero, which joints stop the arm when
they are missing, and what the gripper servo reports, as it has no sensor.
