# CAN messages of the STM32 boards, and what ROS has to change

State: 2026-12-19. Covers the wheel, link base, wrist and gripper firmware in this folder (F401 and F411
versions send the same messages). All projects build without warnings. **Nothing here has been tested on a
board yet.**

Since issue #187 of `rover_2027` the link base, wrist and gripper use the wheels' motor command, heartbeat and sensor
check. **Do not flash them before ROS is changed (section 4): today's ROS sends them the old frames (types 18 and 0),
which the new firmware ignores, so their motors stay off.**

The ROS side was compared with the `rover_2027` branches `main` and `drive-new-stable` on 2026-12-19.

## 1. Basics

- 500 kbit/s. Set by `BITRATE` in each `board_config.h` (500000, 250000, 150000 or 125000; 150000 really runs at 148148).
  All boards on a bus and the Pi must match.
- Standard 11 bit ids, little endian (low byte first).
- `id = node << 5 | type`
- Every board sends its sensor frames every 10 ms and stops its motors after 200 ms without a motor command.

| Board | Project | Node | Bus in ROS |
|---|---|---|---|
| fr | `Blackpill_Wheel_Node_1` | 1 | can0 |
| fl | `Blackpill_Wheel_Node_FL` | 2 | can0 |
| br | `Blackpill_Wheel_Node_BR` | 3 | can0 |
| bl | `Blackpill_Wheel_Node_BL` | 4 | can0 |
| link base | `Blackpill_LB_Node` | 5 (**ROS says 8**) | can1 |
| wrist | `Blackpill_Wrist_Node` | 9 | can1 |
| gripper | `Blackpill_Gripper_Node` | 10 (**not in ROS**) | can1 |

The F401 version of each project has `_F401` at the end of its name.

### All ids (hex)

| Board | Motor command, type 9 | Heartbeat in, type 2 | Heartbeat reply, type 6 | Sensor check, type 3 | Sensors, types 12 and 13 |
|---|---|---|---|---|---|
| fr | 029 | 022 | 026 | 023 | 02C, 02D |
| fl | 049 | 042 | 046 | 043 | 04C, 04D |
| br | 069 | 062 | 066 | 063 | 06C, 06D |
| bl | 089 | 082 | 086 | 083 | 08C, 08D |
| link base | 0A9 | 0A2 | 0A6 | 0A3 | 0AC, 0AD |
| wrist | 129 | 122 | 126 | 123 | 12C, 12D |
| gripper | 149 | 142 | 146 | 143 | 14C, 14D |

## 2. Sensor frame: the same on every board

One frame per motor, 8 bytes, every 10 ms. Raw values only: the boards apply no zero, sign or scale.

| Byte | Content | Type | Not available |
|---|---|---|---|
| 0, bits 0-5 | board time in ms, modulo 64 | 6 bits | |
| 0, bit 6 | limit switch PB2, 1 = pressed (blocks direction 0) | 1 bit | 0 |
| 0, bit 7 | limit switch PB10, 1 = pressed (blocks direction 1) | 1 bit | 0 |
| 1 | current: top 8 bits of the 12 bit ADC reading (`adc >> 4`), 0-255 | uint8 | no marker |
| 2-3 | encoder count, wraps at 65536 | uint16 | |
| 4-5 | AS5600 magnet count, 0-4095 | uint16 | `0xFFFF` = NaN |
| 6-7 | BNO055 gyro X, 1/16 deg/s per count (0.00109083 rad/s) | int16 | `-32768` = NaN |

One step of current is 16 ADC counts, about 13 mV at the pin with a 3.3 V reference. It is **not** amps.

### What each board puts in it

| Board | Type | Motor | Encoder | Current | Switches | Magnet, gyro |
|---|---|---|---|---|---|---|
| wheels | 12 | steering | TIM2 | PB0 | PB2, PB10 | yes |
| wheels | 13 | drive | TIM3 | PB1 | always 0 | NaN |
| link base | 12 | the one motor | TIM3 | PB0 | PB2, PB10 | NaN |
| link base | 13 | no motor: spare encoder and current input | TIM2 | PB1 | always 0 | NaN |
| wrist | 12 | left (`wrist_l`) | TIM3 | PB0 | always 0 | NaN |
| wrist | 13 | right (`wrist_r`) | TIM2 | PB1 | always 0 | NaN |
| gripper | 12 | N20 motor | TIM2 | PB0 | always 0 | NaN |
| gripper | 13 | second encoder and current input | TIM3 | PB1 | always 0 | NaN |

### Example

`02C  A5 0F 40 9C 00 04 CA 01` is the steering of fr: time 37 ms, PB2 free, PB10 pressed, raw current 15,
encoder 40000, magnet 1024 (90 degrees before the zero is taken off), rate 458 counts = 0.50 rad/s.

## 3. Motor command, heartbeat and sensor check: the same on every board

**Motor command, type 9.** 5 bytes, on the gripper 6. Any other length is ignored.

| Byte | Content |
|---|---|
| 0-1 | motor **2** duty, int16, -1000 to 1000 |
| 2-3 | motor **1** duty, int16, -1000 to 1000 |
| 4 | sequence, 1-255; 0 is the safe frame and stops the motors |
| 5 | gripper only: servo position, 0-255 |

Motor 2 comes first: that is the order the wheels always had.

| Board | Motor 1 | Motor 2 |
|---|---|---|
| wheels | steering | drive |
| link base | the one motor | none, duty ignored |
| wrist | left (`wrist_l`) | right (`wrist_r`) |
| gripper | N20 motor | none, duty ignored |

- A frame with either duty outside the range is ignored, also when that motor does not exist.
- A positive duty sets the DIR pin high, as direction 1 did in the old frames.
- 200 ms without a command stops the motors.
- Wheels (steering) and link base: the switches stop the motor on the board. PB2 blocks direction 0 (negative duty),
  PB10 blocks direction 1 (positive duty). `Blackpill_Wheel_Node_BR_F401` and `_BL_F401` (back wheels) have the two swapped: PB10
  blocks direction 0 and PB2 direction 1. Their bits 6 and 7 and their limit1 and limit2 swap too, so on every board
  bit 6 and limit1 belong to direction 0.
- Gripper servo: 0 = 1000 us, 255 = 2000 us. It gets no pulse until the first command. **With sequence 0, and when
  commands stop, the servo holds its position:** byte 5 of a safe frame is ignored, so a stop can't drop the load.

**Heartbeat, type 2, 2 bytes in. Reply, type 6, 8 bytes**

| Byte | Content |
|---|---|
| 0-1 | sum of the two request bytes, uint16 |
| 2 | state bits, below |
| 3 | protocol version, **3** |
| 4-5 | config hash, uint16 |
| 6 | last motor command sequence, not counting 0 |
| 7 | always 0 |

| State bit | Meaning | Boards |
|---|---|---|
| 0 | restarted: first second after the first reply | all |
| 1 | limit1: PB2 pressed | wheels, link base |
| 2 | limit2: PB10 pressed | wheels, link base |
| 3 | not used | |
| 4 | magnet lost for more than 200 ms | wheels |
| 5 | motor command timed out | all |

A bit a board doesn't have is always 0.

| Board | fr | fl | br | bl | link base, wrist, gripper |
|---|---|---|---|---|---|
| Config hash in the firmware | `0x7623` | `0xDA58` | `0x091B` | `0x49E1` | `0x0000`, **placeholder** |

ROS calculates a hash for the wheels only. Until it does for the other boards their hash stays 0, which ROS refuses
as "flashed with another configuration". The value is `CONFIG_HASH` in each project's `Core/Inc/board_config.h`.

**Sensor check, type 3.** Any frame with this id is answered on the same id with 4 bytes: AS5600 status, BNO055
status, BNO055 ok (0 or 1), I2C error count. The link base, wrist and gripper have none of these and answer four zeros.

## 4. What ROS has to change

Start from `drive-new-stable`. `main` still expects protocol 1 and the old type 4 sensor frame of the wheels.

| Board | Works with `drive-new-stable` today? |
|---|---|
| wheels | Yes, except the currents: the boards send an unsigned raw reading, ROS reads it as signed amps |
| link base, wrist | **No**: ROS sends and expects the old frames. The link base also has another node id there (8) |
| gripper | **No**: it was removed from ROS on 2026-12-15 (`b9b41ce9`) |

### 4.1 One class for all boards, in `configs/can/boards.yaml`

1. Rename class `wheel` to `stm32` and use it for fr, fl, br, bl, `wrist` and `base`. Remove the classes `wrist` and
   `base`. The command, heartbeat and sensor frames stay as they are in `wheel`, apart from:

```yaml
status:
  field: heartbeat_reply.state
  bits: {restarted: 0, limit1: 1, limit2: 2, magnet_lost: 4, motors_timed_out: 5}
# in motor1_sensors and motor2_sensors:
motor1.current: {offset: 1, type: uint8, unit: adc}
motor2.current: {offset: 1, type: uint8, unit: adc}
```

2. Set `node_id: 5` for `base`.
3. Add class `stm32_servo` and a board `gripper` (node 10, can1). The class is `stm32` with this command:

```yaml
motors:
  direction: tx
  type: 9
  length: 6
  kind: command
  safe: [0, 0, 0, 0, 0, 0]
  period: 0.01
  timeout: 0.2
  fields:
    motor2.duty: {offset: 0, type: int16, full: 1000, unit: duty}
    motor1.duty: {offset: 2, type: int16, full: 1000, unit: duty}
    sequence: {offset: 4, type: uint8, counter: [1, 255], unit: count}
    servo: {offset: 5, type: uint8, full: 255, unit: servo}
```

These edits have not been tried in ROS yet.

### 4.2 Code that goes with it

- `rover_configs/wheel_boards` (`config_loader.py`, `parameter_composer.py`, `header_writer.py`) knows the four wheels
  only. It has to give every `stm32` board a config hash, without wheel calibration for the arm boards.
- `class_frames.py` and `wheel_boards_node.py` use the old class, frame and status names (`wheel`, `wrist`, `base`,
  `steer_cut`).
- `servo` is a new field: in `Stm32BoardCommand.msg`, in `stm32_fields_logic.cpp` and in `board_messages.py`.
- The check in `configs_check.py` that refuses the word "gripper" has to go, and arm control needs its gripper commands
  back.
- Readers of the link base and wrist find the count in `encoder` instead of `angle`, and the current is 0-255 instead
  of 0-4095. Both link base switches belong to motor 1; before, the second was `motor2.limit2`.
- ROS sends motor 2 of the link base too (`base_2` in `configs/arm/boards.yaml`). The board ignores it.
- No node sends `steer_end` (type 10) any more, and this firmware ignores it. **There is no 130 degree stop on the board,
  only the limit switches.**

### 4.3 Order

1. Finish the ROS config. The new status names and current type **change the hashes of the wheels too**.
2. Calculate the hash of all 7 boards from the final config and put each in `CONFIG_HASH` of its `board_config.h`.
3. Flash all 7 boards and update ROS in one go. Before that, the wheels keep working with what they have now.

Amps are made in ROS by the board nodes, from the sensor of each motor in `configs/can/current_sensors.yaml`. The
op-amp's formula there is a placeholder. A change there needs no reflash.

## 5. To check on the bench

Lift the wheels and keep the power stop in reach.

| Check | Why |
|---|---|
| Turn one motor at a time on the wrist and gripper: does the count change in the right frame? | The encoder to motor pairing is assumed |
| Same for the currents, also on fl and bl | fl and bl have their two PWM outputs swapped, but the current inputs are not: steering and drive current may be swapped there |
| Send 10 % duty to motor 1 of the link base (`cansend can1 0A9#0000640001`): it turns, and stops after 200 ms | Motor order and command timeout |
| The same with sequence 0 (`0A9#0000640000`): it does not turn | Safe frame |
| Press each link base switch: only its own direction stops | Limit switch wiring |
| Gripper: send a servo position, then a frame with sequence 0: the servo holds | Safe frame must not drop the load |
| `cansend can1 0A2#0102`: the link base answers `0A6` with `03 00` first and `03` in byte 3 | Heartbeat |
| Each motor's direction against its encoder | No signs are applied on the board |
| Raw current with the motors off | This is the reading at 0 A that `configs/can/current_sensors.yaml` has to give (128 with the placeholder values) |
| `candump can0` and `candump can1`: is each sensor id there about 100 times per second? | Confirms node ids and rate |

Bus load, worst case with bit stuffing: about 30 % on can0 for the sensor frames and 100 Hz commands of four wheels. At
`BITRATE` 150000 it would be about 101 %, at 250000 about 60 %.

Changing `BITRATE` also needs `bitrate` in ROS `configs/can/buses.yaml` (148148 for 150000). It is part of the wheels'
config hash, so their `CONFIG_HASH` then has to be recalculated.
