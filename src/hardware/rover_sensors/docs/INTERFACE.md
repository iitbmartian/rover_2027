# rover_sensors interface

What each node reads, what it publishes and how its settings are laid out. The topic list with QoS is
`contract.yaml`; names are set in `rover_can/config/can_topics.yaml`.

## Nodes

| Controller | Node | Input topic | Output | Board | Bus |
|---|---|---|---|---|---|
| STM32 Black Pill | `wheel_sensor` | `can/{fr,fl,br,bl}/rx` | `hw/drive/wheel_state`, `hw/drive/limit`, `diagnostics` | four wheel boards | `can0` |
| STM32 Black Pill | `wrist_sensor` | `can/wrist/rx` | `wrist_readings`, `diagnostics` | wrist | `can1` |
| STM32 Black Pill | `base_sensor` | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` | link base | `can1` |
| STM32 Black Pill | `gripper_sensor` | `can/gripper/rx` | `gripper_readings`, `diagnostics` (ERROR while not streaming) | gripper | `can1` |
| STM32 Black Pill | `drive_sensor` (Python) | `hw/drive/wheel_state`, `can/health`, `mobility/applied_effort` | `mobility/wheel_feedback`, `mobility/joint_states` | none, the drive adapter | none |
| ODrive | `odrive_sensor` | `can/{shoulder,elbow}/rx` | `odrive_status` (per heartbeat, and once when a ready axis goes silent), `diagnostics` | shoulder and elbow | `can1` |

The Black Pill nodes are one class, `BoardSensorNode`. The four plugins `WheelSensorNode`, `WristSensorNode`,
`BaseSensorNode` and `GripperSensorNode` are that class under the node name that the parameter file of the board is
written for. The board class (`wheel`, `wrist`, `base`, `gripper`) is the parameter `class`, which `rover_configs`
writes from `configs/can/nodes.yaml`; it selects the decoder of that class. A new class of Black Pill board adds a
decoder in `stm32_blackpill/` and a line in `BoardSensorNode::make_decoder`.

Sensor nodes send nothing to a bus. The board nodes start with `sensors.launch.py` (or `mobility.launch.py domain:=real can:=true`),
`drive_sensor` with `mobility.launch.py domain:=real`.

## Values

No frame type, length, offset, scale, board name or node id is written in the C++ code. Each comes from the parameter
file that `rover_configs` writes for the node from `configs/can/`. A node that misses one stops at start with
`parameter <name> is unset`. What stays in the node files of this package is behaviour: history depths,
diagnostics rates, the active ODrive axes and the wiring in `config/directions.yaml`.

## Boards

- Settings are in `config/wheels.yaml` and `config/arm.yaml`; the sending side's are in `rover_actuators`. The byte
  codec is `rover_can`'s `rover_can_codec`.
- `diagnostics` has one status `<node>: <board>` per board: `board`, `decoded`, `ignored` (short or unreadable
  frames, WARN while new ones come), `refused` (always 0). A board whose decoding throws is disabled and reports
  ERROR; the other boards go on.

### Wheel boards

- Every sensor frame becomes one `rover_msgs/WheelBoardState`, stamped with the time the kernel got it: currents,
  wheel speed (rad/s), steering angle (rad), NaN for a value the board marks unknown, and `flags`.
- `READY` is set only after a heartbeat reply of a board that has not just restarted and has the right protocol
  version and config hash (`config_hash.<w>`, given by the launch file; -1: not checked, which the launch
  gives while values of that board in `configs/` are still to be confirmed).
- Every limit frame is a `rover_msgs/WheelLimitEvent` on `hw/drive/limit`; the board itself blocks that steering
  direction.

## Drive sensor

`drive_sensor` turns the wheel states into `mobility/wheel_feedback` and `mobility/joint_states`: the wheel angle is
the integrated speed (a gap longer than `max_gap` is not integrated), the steering rate comes from the angle over
`steer_rate_window`. A wheel that is not `READY`, or not healthy in a `can/health` younger than `health_timeout`, is
left out. The board fuses the steering angle and keeps its zero, so ROS has no steering filter and no zero offset.

`drive_sensor` is built on `FeedbackNode` of `rover_drive_adapter_kit` (joint mapping `joints.<joint>.*`, source timeout,
feedback out), as are the simulated targets' adapters. The effort in the feedback is what `drive_actuator` published
last on `mobility/applied_effort`; NaN when there is none within `applied_effort_timeout`. Every wheel state is used,
at the time in its header. `backend: dryrun` subscribes nothing. Parameters are in `drive_sensor` of `configs/mobility/targets/real_drive.yaml`; `require_health` and `health_timeout` come from `configs/mobility/board_health.yaml`.

### Feedback timing

With `feedback_on_complete`, `wheel_feedback` is published once new states of all four wheels are in. When no set
completes for `feedback_max_wait`, the timer publishes what is fresh at `update_rate`. A sample stamped more than
`max_stamp_offset` from the node clock is dropped and warned about.

## Directions and swaps

Every two way choice about what is read is in `config/directions.yaml` (what is sent: the file of the same name in
`rover_actuators`). Change the file and restart; as it is, it changes nothing.

| Node | Setting | `true` / `false` |
|---|---|---|
| `base_sensor` | `swap_limit_switches` | `true`: left and right exchanged in `ls_base` |
| `base_sensor` | `limit_pressed_is_one` | `false`: a pressed switch reads 0 |

Directions of the wheel motors and sensors are set in the wheel firmware (`configs/boards/`).
