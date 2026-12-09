# rover_sensors

Everything the rover reads: the frames of the CAN boards turned into reading topics. It is the sibling of
[`rover_actuators`](../rover_actuators/README.md), which sends to the boards, and uses the same folders by
actuator kind. `rover_can` owns the bus, and its `can_manager` judges the heartbeat replies. Sensor drivers of
their own (IMU, GPS and others) get a folder of their own when they come.

## Sensor kinds

| Kind | Node | Input topic | Output | Board | Bus |
|---|---|---|---|---|---|
| wheel | `wheel_sensor` | `can/{fr,fl,br,bl}/rx` | `hw/drive/wheel_state`, `hw/drive/limit`, `diagnostics` | four wheel boards | `can0` |
| wheel | `drive_sensor` (Python) | `hw/drive/wheel_state`, `can/health`, `mobility/applied_effort` | `mobility/wheel_feedback`, `mobility/joint_states` | none, the drive adapter | none |
| arm | `wrist_sensor` | `can/wrist/rx` | `wrist_readings`, `diagnostics` | wrist | `can1` |
| arm | `base_sensor` | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` | link base | `can1` |
| gripper | `gripper_sensor` | `can/gripper/rx` | `gripper_readings`, `diagnostics` (ERROR while not streaming) | gripper | `can1` |
| odrive | `odrive_sensor` | `can/{shoulder,elbow}/rx` | `odrive_status` (per heartbeat, and once when a ready axis goes silent), `diagnostics` | shoulder and elbow ODrives | `can1` |

Sensor nodes send nothing to a bus. The board nodes start with `rover_bringup`'s `can_hardware.launch.py`,
`drive_sensor` with its `mobility.launch.py domain:=real`. Topics are listed in `contract.yaml`.

## Where things are

| To change | Look in |
|---|---|
| how a wheel frame becomes `WheelBoardState`, the READY rule | `wheel/` (C++), `board_state.hpp` and `wheel_frame_codec.hpp` |
| how states become wheel feedback | `rover_sensors/wheel/` (Python, `drive_sensor`) |
| wrist and link base readings, the limit switches | `arm/` |
| the gripper readings and the streaming check | `gripper/` |
| ODrive readiness from heartbeats | `odrive/` |
| a board's rx topic, frame counts and diagnostics entry | `shared/board_reader.hpp` |
| settings and received layouts | `config/` |

```text
include/rover_sensors/<kind>/   headers of the logic
src/<kind>/                     <name>_node.cpp (thin ROS node), <name>_logic.cpp (logic)
rover_sensors/wheel/            Python: drive_sensor_node.py, board_gate.py, wheel_track.py, rate_window.py
  kinds: wheel/  arm/ (wrist, link base)  gripper/  odrive/  shared/
```

A new kind follows the steps of [Add an actuator kind](../rover_actuators/README.md#add-an-actuator-kind), reading side:
a `<kind>_sensor_node.cpp` with a `BoardReader`, its logic beside it, the layout of the board in
`configs/can/classes/`.

## Boards

- Settings and received layouts are in `config/wheels.yaml` and `config/arm.yaml`; the sending side's are in
  `rover_actuators`. The byte codec is `rover_can`'s `rover_can_codec`.
- `diagnostics` has one status `<node>: <board>` per board: `board`, `decoded`, `ignored` (short or unreadable
  frames, WARN while new ones come), `refused` (always 0).

### Wheel boards

- Every sensor frame becomes one `rover_msgs/WheelBoardState`, stamped with the time the kernel got it: currents,
  wheel speed (rad/s), steering angle (rad), NaN for a value the board marks unknown, and `flags`.
- `READY` is set only after a heartbeat reply of a board that has not just restarted and has the right protocol
  version and config hash (`config_hash.<w>`, given by the launch file; -1: not checked).
- Every limit frame is a `rover_msgs/WheelLimitEvent` on `hw/drive/limit`; the board itself blocks that
  steering direction.

## Drive sensor

`drive_sensor` turns the wheel states into `mobility/wheel_feedback` and `mobility/joint_states`: the wheel angle
is the integrated speed (a gap longer than `max_gap` is not integrated), the steering rate comes from the angle
over `steer_rate_window`. A wheel that is not `READY`, or not healthy in a `can/health` younger than
`health_timeout`, is left out. The board fuses the steering angle and keeps its zero, so ROS has no steering
filter and no zero offset.

`drive_sensor` is built on `FeedbackNode` of `rover_drive_adapter` (joint mapping `joints.<joint>.*`, source
timeout, feedback out), as are the simulated targets' adapters. The effort in the feedback is what `drive_actuator`
published last on `mobility/applied_effort`; NaN when there is none within `applied_effort_timeout`.
Every wheel state is used, at the time in its header. `backend: dryrun` subscribes nothing.
Parameters are in `config/real_drive.yaml`, names in `rover_can/config/can_topics.yaml`.

### Feedback timing

With `feedback_on_complete`, `wheel_feedback` is published once new states of all four wheels are in. When no set
completes for `feedback_max_wait`, the timer publishes what is fresh at `update_rate`. A sample stamped more than
`max_stamp_offset` from the node clock is dropped and warned about.

## Directions and swaps

Every two way choice about what is read is in `config/directions.yaml` (what is sent: the file of the same name
in `rover_actuators`). Change the file and restart; as it is, it changes nothing.

| Node | Setting | `true` / `false` |
|---|---|---|
| `base_sensor` | `swap_limit_switches` | `true`: left and right exchanged in `ls_base` |
| `base_sensor` | `limit_pressed_is_one` | `false`: a pressed switch reads 0 |

Directions of the wheel motors and sensors are set in the wheel firmware (`configs/boards/`).

## Run

```bash
rover build rover_sensors
rover test unit rover_sensors     # logic: frame decoding, readiness, wheel tracking
rover test ros2 rover_sensors     # nodes with fake boards and contract
```

Topics are listed in `contract.yaml`.
