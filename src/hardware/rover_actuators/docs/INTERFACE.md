# The electronics interface

What the boards are sent: the wheels on `can0` and the wrist and link base on `can1` by the board nodes of
`rover_can_boards`; the ODrives on `can1` by `rover_actuators`. Folders and nodes are in the [README](../README.md).

## Chain

```
mobility/effort_cmd -> wheel_boards (rover_drive_control) -- hw/<w>/command --> <w>_board (rover_can_boards)
<w>_board -- can/<w>/tx --> rover_can_bus -- socketcan --> wheel board <w> -> motor drivers
wheel board <w> -> rover_can_bus -- can/<w>/rx --> <w>_board -- hw/<w>/state, hw/<w>/health --> wheel_boards
```

Start `mobility.launch.py domain:=real can:=true`: it starts `wheel_boards` and `hardware.launch.py` of
`rover_bringup` (the buses and the board nodes). Check that the channel is `can0` (not the virtual `vcan0`), then
start the drive stack. The electronics `can_controller` and `mobility_can` nodes are not used with these nodes: do not
run them, they would drive the same bus. Their own drive node must not run either, it drives the same boards.

`wheel_boards` sends one `Stm32BoardCommand` per wheel board with the duties already signed and scaled. The wheel's
board node encodes it into one `motors` frame of 5 bytes on `can/<w>/tx`, with a sequence number of its own. A board
that `hw/<w>/health` reports not ready is sent no command. While `safety/brake` is engaged the board node sends the
class's safe frame (zero duty). Topics and decoding are in the
[rover_can_boards README](../../can_bus/rover_can_boards/README.md).

CAN frames, to read `candump`: 11 bit id = node << 5 | type, little endian. Layouts, types and node ids are
settings (`configs/can/boards.yaml`, `configs/can/boards.yaml`). "Out" is to the board.

| Boards (node) | Type | Direction | Bytes |
|---|---|---|---|
| wheels FR 1, FL 2, BR 3, BL 4 | see `configs/can/boards.yaml`, class `wheel` | both | `sensors`, `motors`, `heartbeat`, `heartbeat_reply`, `limit` |
| | 1 | in | 4: steering angle uint16 (12 bit), steering rate int16 |
| | 2 / 6 | out / in | heartbeat [a, b] / their sum, uint16 |
| | 3 / 3 | out / in | sensor check, no data / 4: AS5600 status (bit 5: magnet), BNO055 status, BNO055 ok, I2C errors |
| | 7, 8 | out | 2: [direction, PWM], steering and drive |
| | 10 | in | 2: [left, right] limit switch, on a change |
| wrist 9, link base 8 | 0 / 1 | out / in | heartbeat [a, b] / their sum: wrist uint16, base one byte |
| wrist, link base | 18 (0x12) | out | 4: [direction 1, PWM 1, direction 2, PWM 2] |
| wrist | 2 | in | 8: count 1, count 2, current 1, current 2, uint16 |
| link base | 2 | in | 6: count 1, count 2 (wraps at 5000), current, uint16 |
| | 10 | in | 2: [left, right] limit switch, on a change |

## Wrist and link base

`arm_boards` of `rover_arm_control` sends each of the two boards one `Stm32BoardCommand` on `hw/wrist/command` and
`hw/base/command`, with the duty of each motor (-1 to 1 of full PWM) already signed by its motor map in
`configs/arm/boards.yaml`. The board's node (`wrist_board`, `base_board` in `rover_can_boards`) encodes it into the
`motors` frame of 4 bytes, type 18 (direction and PWM of each motor), and publishes the frames of the board as
`Stm32BoardState` on `hw/<board>/state`. The layouts are in `configs/can/boards.yaml`. The zero after a stop and the
command age are `arm_boards`'. While `safety/brake` is engaged the board node sends the safe frame (both PWM zero).

A command has to keep coming: after `can_bus.command_timeout` (0.2 s) of silence the motors get zero PWM. The
board nodes send each board's heartbeat, and report a board that does not answer on `hw/<board>/health`.

The ODrives are split: `shoulder_sensor` and `elbow_sensor` (`rover_sensors`) read the boards, `shoulder_actuator`
and `elbow_actuator` send to them. `hw/arm/<b>/odrive_status` (`rover_msgs/OdriveStatus`) carries the ODrive's heartbeat and
whether its axis is ready; without a ready status younger than `heartbeat_timeout` the axis's commands are refused.

## Shoulder and elbow ODrives

| Topic | Type | Content |
|---|---|---|
| `arm_position_commands` | `rover_msgs/ArmCommand` | joint position (rad), or velocity (rad/s) with `pos_vel` false |
| `hw/arm/<b>/odrive_status` | `rover_msgs/OdriveStatus` | from `<b>_sensor`: whether its axis is ready |

Each ODrive has its own node: `shoulder_actuator` takes `pos1` and `vel1` of the command, `elbow_actuator` `pos2` and
`vel2` (parameter `axis`). A node sends closed loop, then position control, to its axis until its status confirms it,
then the setpoints (node ids 6 and 7, frame types in `configs/can/boards.yaml`, class `odrive`). An axis is judged alone:
nothing is sent to it unless it is ready and its part of the command is inside its limits, whatever the other axis
does.

## What the board firmware still has to change

Found by reading the firmware.

| Boards | Change | Until then |
|---|---|---|
| wheels | the final frames of class `wheel` (`docs/plans/2026-12-08-wheel-ros.md`) | ROS reads no other wheel frames |
| wheels | the command rules F1 to F5 of the section above (newest frame only, stale by sequence, zero at boot) | an old command can still sit in the board's receive buffer after a stall |
| wrist, link base | give one of them another node id: both use 9 (here: wrist 9, base 8) | the base is not reached, and a base on the bus acts on the wrist's commands and answers its heartbeat |
| link base | retry a failed CAN start | a power cycle |
| link base | pull resistors on the limit switch pins, if the wiring has none | switches may read at random |
| all | check the MCP2515 crystal: the wheel code assumes 8 MHz, the other boards' bit timing 16 MHz | a wrong one gives a wrong bit rate |
| all | check the direction pins and signs on a test stand | every direction is a setting (`wheel_boards` signs, the motors of `configs/arm/boards.yaml` for the wrist and link base, `config/directions.yaml` of this package for the ODrives), none verified |

## What the board firmware does with commands

The software sends the newest command only: each topic and the driver keep one waiting command per board and
frame type (latest wins), and a board that comes back after a restart is sent commands given after its return.
The board completes this on its side, so that a command that waited in a buffer never moves a motor. The items
are for the wheel boards (class `wheel`) and read the frame fields of `configs/can/boards.yaml`, class `wheel`; the
other STM32 boards take the same rules for their `motors` frame. Each item has a check that a person runs on a
bench with the wheel off the ground.

| # | The board | Fields it relies on | Check |
|---|---|---|---|
| F1 | On every receive, drains the CAN receive FIFO of the controller and its software buffer into one pass, applies the last `motors` frame of that pass once, and handles the other frame types in arrival order | `motors.drive`, `motors.steer`, `motors.sequence` (offset 4); `heartbeat_reply.overflows` (offset 7) | Hold the main loop, send `motors` frames with drive 1 to 20 (sequence 1 to 20), release it: the motor goes to drive 20, no step through the others, and `overflows` stays 0 |
| F2 | Treats a `motors` frame as old when its `sequence` is not ahead of the last applied one (the counter runs 1 to 255 and wraps to 1; 0 is the safe frame), and drops it | `motors.sequence`, `heartbeat_reply.last_sequence` (offset 6) | Send sequence 10, then 9: the board keeps 10 and `last_sequence` reads 10. Send 255, then 1: 1 is ahead and is applied |
| F3 | Treats the command as stale after N board cycles without a new sequence, with N = `motors.timeout` / `settings.board_period` (0.2 s / 0.02 s = 10), applies the safe frame (`motors.safe`, both PWM at 0) and sets the `motors_timed_out` bit | `motors.timeout`, `settings.board_period`, `heartbeat_reply.state` bit 5 (`settings.state_bits.motors_timed_out`) | Stop sending: both motors reach PWM 0 within 10 cycles and the bit is set. The next fresh frame clears it |
| F4 | Holds PWM 0 on both motors from reset until the first fresh `motors` frame arrives, and flushes the receive FIFO and the software buffer once the CAN controller is up, so nothing sent before the restart is read | `motors.sequence`, `heartbeat_reply.state` bits 0 (`restarted`) and 5, `heartbeat_reply.last_sequence` | Reset the board while commands stream: PWM stays 0 and `last_sequence` reads 0 until the first frame sent after the reset, whose sequence is then applied |
| F5 | Reports what it did in every `heartbeat_reply`, so the software can see a restart and the last command used | `heartbeat_reply.state` bit 0 (`restarted`, held for `settings.restarted_hold` after the first reply), `last_sequence`, `config_hash` | After a reset the replies have `restarted` set and `last_sequence` 0 until the first command, and `restarted` clears `settings.restarted_hold` after the first reply |

Each item is a firmware change that is checked on the board. The ROS side of these rules is proved
with the fake wheel board (`FakeWheelBoard` in `src/tests/support/rover_fakes`), which follows F3 and F5 and
restarts with its motors at zero as F4 says; it leaves F1 and F2 to the board.

## Bench test without the rover

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=keyboard   # with rover_fakes bench.launch.py
```

## Before every rover test

Run with the wheels off the ground and the brake engaged, and release it only when a step needs motion.

1. **Every wheel board answers.** `rover can status` shows every board healthy. Turn each wheel by hand: only its
   `hw/<board>/state` values change.
2. **Every wheel is ready.** `ready` of each `hw/<board>/health` is true for all four wheels.
3. **Angles are right.** The angles in `mobility/wheel_feedback` follow the real
   wheels in direction and settle within about 0.2 s.
4. **No dropped samples.** `wheel_boards` does not warn about samples stamped far from the node clock.
5. **A lost board stops its wheel alone.** With a small command driving, unplug one wheel board: `mobility/state` keeps
   `state` 1 and its `reason` names that wheel (`fl: no feedback for 0.4 s`), that wheel's duty goes to zero and the other three
   keep theirs. Plug the board back in and the wheel runs again by itself.

## Steering zero

The wheel board measures and keeps the steering angle and its zero (`configs/can/boards.yaml`). ROS has no zero offset.

## Known gaps

- By its code the wheel firmware stops the motors after 200 ms without a PWM command.
  `rover_can_bus` also zeros them after its `command_timeout`.
- There is no hardware e-stop in this software.

## Open questions

Each has a guess in `configs/mobility/targets/real_drive.yaml` or the model, and is one setting to change.

| # | Question | Guess now |
|---|---|---|
| Q2 | Does the wheel firmware stop the motors when commands stop? | its code does, after 200 ms |
| Q3 | Drive encoder counts per wheel turn, gear ratios, motor constants, deadband, maximum duty, bus voltage | 1024 counts, 24 V, ratio 50 drive and 100 steering, deadband 0.05, maximum 0.9 |
| Q4 | Real steering range, and which way positive counts turn | 90 degrees each way, left positive |
| Q5 | For each motor: does positive duty move the joint the way its encoder counts up? | yes |
| Q6 | Which joystick and which axis and button layout? Is a dead man wanted? | Xbox style, dead man on LB |
| Q7 | Real wheelbase, track and wheel radius. The electronics code assumes 0.90 by 0.70 m | model values, 0.745 by 0.436 m, radius 0.150 m |
| Q8 | Is there a hardware e-stop, and should ROS see it? | software brake only |
| Q15 | Gains on the rover | simulator gains, lower drive gains |
| Q16 | Send rate of the motor and sensor frames, and their delay | 20 Hz or more, 100 Hz control. The firmware sends at 2 Hz today |
| Q18 | Is `direction` true forward on every motor? | yes |
| Q19 | Steering quadrature counts per turn (the absolute angle is 12 bit, the rate 1/16 deg/s per count) | 256 counts |
| Q21 | Is the CAN node id shifted by 5 or 6 bits in the wheel firmware? | 5 |
| Q22 | Real break away duty of each motor | 0.05 |
| Q23 | Does parked steering hunt on the noise of the absolute angle? | steering deadzone 0.007 rad |
| Q24 | Do the boards send nothing before their first reading, and can they report the applied duty? | not yet |
