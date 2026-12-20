# rover_fakes

Stand-ins for hardware, for tests and bench checks. It sits in the `tests` group, takes the arguments of `mobility.launch.py` of `rover_bringup` for the
mock stack, and has five launch files that start only fakes or a drive stack on them.

| Launch file | Starts |
|---|---|
| `mock.launch.py` | the drive stack of `rover_bringup` `mobility.launch.py` with `mock_adapter` and the robot model beside it (the job of `joints.launch.py` on the other targets), the brake and the operator input. Wheel odometry publishes `odom`, as no estimator runs |
| `bench.launch.py` | the real rover's drive stack (`wheel_joints`), the board nodes `fr_board` ... `bl_board` and `fake_wheels` |
| `arm.launch.py` | the whole arm stack (`arm_joints`, the arm controls with the IK, the brake) on `fake_arm`, with both zeros set. `input:=keyboard` adds the keyboard window |
| `unity.launch.py` | the drive stack on a fake Unity: `joints.launch.py domain:=unity` and `mobility.launch.py parameters:=unity`, with the file of the Unity mode in `extra_params`. A test process (`fake_unity.py`) stands in for Unity. No brake or teleop runs here |
| `fakes.launch.py` | one fake alone: `node:=mock_adapter` (default) or `node:=fake_wheels` |

## Fake wheel boards

| Stand-in | For | File |
|---|---|---|
| `FakeWheelBoard` | one board on the CAN bus: heartbeat reply, motors and their timeout, sensor and limit frames | `rover_fakes/wheels/wheel_board.py` |
| `fake_wheels` | the CAN driver and the four boards: reads `can/<w>/tx`, sends `can/<w>/rx` | `rover_fakes/wheels/fake_wheels_node.py` |

`fake_wheels` answers heartbeat requests as the firmware does, takes the motors frame with its 200 ms
timeout, sends the sensors frame at the board period and a limit frame on a change, so the real board
nodes of `rover_can_boards` and `wheel_joints` run on it. The CAN tests put `FakeWheelBoard` on `vcan0`
through `src/tests/support/fakes/firmware_boards.py`.

## Fake arm

`fake_arm` stands in for the shoulder and elbow ODrives, their board nodes and their command muxes. It takes
`hw/<b>/controls_command` and publishes `hw/<b>/state` and `hw/<b>/health`, so `arm_joints`, the arm controls and the
IK run on it without a bus. `FakeOdrive` (`rover_fakes/arm/fake_odrive.py`) holds the axis: its states, its watchdog,
an error, a stuck motor and a restart. It moves as told at once; it has no load, so it shows no tuning.

```bash
ros2 launch rover_fakes arm.launch.py
ros2 service call /arm/set_mode rover_msgs/srv/SetArmMode "{mode: ik}"
ros2 action send_goal /arm/move rover_msgs/action/ArmMove "{y: -0.45, z: 0.2}" --feedback
rviz2 -f arm/base_link          # add RobotModel with the topic arm/robot_description and the TF prefix arm
```

## Mock drive adapter

`mock_adapter` stands in for the wheels: it takes `mobility/effort_cmd` (`JointState`, -1 to 1 per joint; an effort older
than `effort_timeout`, 0.25 s, counts as zero) and publishes `mobility/joint_states` and `mobility/joint_health`, as
every target does. Each joint is a DC motor driving an inertia with friction, moved by the time that really passed
between two steps (at most `MAX_STEP`, 0.5 s). It shows that the pipeline works; it is not the rover's physics. The
raw board path of the real rover is tested with `fake_wheels` and `bench.launch.py`.

## Run

```bash
rover build rover_fakes
ros2 launch rover_fakes mock.launch.py input:=keyboard      # arguments of mobility.launch.py
ros2 launch rover_fakes mock.launch.py publish_odom:=true   # as the system check mobility runs it
ros2 launch rover_fakes bench.launch.py                     # wheel_joints and the board nodes on fake wheel boards
ros2 launch rover_fakes fakes.launch.py node:=fake_wheels   # one fake alone
```

The mock stack starts the brake released, so the rover moves on the first command. `fakes.launch.py` takes `params`,
`late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`.

| Task | File |
|---|---|
| the motor simulation node | `rover_fakes/mock/mock_adapter_node.py` |
| its settings: noise, encoder counts, shaping | `config/mock_drive.yaml` |
| the launch files | `launch/` |

`fake_power_box` is the third fake: the power box's WebSocket server, for `power_box_bridge` of
[rover_health](../../../hardware/rover_health/README.md) (`ros2 run rover_fakes fake_power_box --ros-args --params-file
<share>/config/fake_power_box.yaml`).

Topics: `mobility/effort_cmd` (mock adapter) and `can/<w>/tx` (fake wheels, one per wheel: fr, fl, br, bl) in,
`mobility/joint_states`, `mobility/joint_health` (mock adapter) and `can/<w>/rx` (fake wheels) out, with types and QoS in [`contract.yaml`](contract.yaml).

### Check that it works

```bash
ros2 node list | grep -E 'mock_adapter|wheel_controller|brake'   # mock.launch.py: the adapter, the controls, the brake
ros2 topic hz mobility/joint_states                              # the adapter's feedback, the same topic as every target
ros2 topic echo mobility/joint_health --once --field status      # top row `joint_states`, one row per joint
ros2 topic echo mobility/state --once                            # `running` with a command, else the reason
ros2 node list | grep -E 'fr_board|wheel_joints|fake_wheels'     # bench.launch.py: boards, joints and the fakes
ros2 topic echo hw/fr/health --once                              # bench.launch.py: the fake board reports ready
```

### Troubleshooting

| Symptom | Cause | What to do |
|---|---|---|
| `mobility/state` says `no_joint_states` | `mock_adapter` is not running | `fakes.launch.py` alone starts it; `mock.launch.py` starts it with the controls |
| `bench.launch.py`: `hw/fr/health` is not ready | the fake board has not answered the heartbeat yet, or `fake_wheels` is down | `ros2 node list`; the board nodes ask again every `heartbeat.period` |
| a second teleop fights the brake | two `brake` nodes on one network | start the other with `brake:=false` |
| the launch refuses a parameter file | it holds a block of a node that is gone | the message names the node that replaces it |

## Test

```bash
rover test rover_fakes
```

Suites: `src/tests/ros2/support/rover_fakes` (fake wheels, mock adapter, wheel board). `src/tests/ros2/system/mobility`
starts `mock.launch.py` as real processes.
