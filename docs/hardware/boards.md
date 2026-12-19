# The boards: what each does and how it is driven

The CAN boards of the rover, their peripherals and motors, the protocol every board speaks and the rules for adding one.
The package that serves them is [rover_can_boards](../../src/hardware/can/rover_can_boards/README.md); the bus is
[rover_can_bus](../../src/hardware/can/rover_can_bus/README.md) and [docs/can](../can/README.md). What the
firmware must do, and the checks on a real board: [board-firmware](board-firmware.md).

## Who owns what

| Part | Owns |
|---|---|
| board node `<board>_board` (`rover_can_boards`) | decoding and encoding the frames of its board with the protocol's own scaling, the heartbeat and its verdict, the safe frame at a restart. No signs, limits, pacing or joint names |
| `wheel_boards` (`rover_drive_control`) | the mobility physics and safety of the wheels: deadband, maximum duty, start and stop effort, send pacing, the effort timeout, the health gate, which motor steers and which drives, the sign of each duty |
| `arm_boards` (`rover_arm_control`) | the arm's: which board motor each arm motor drives and its sign, the zero lock, the command age, the ODrive start sequence, turns from gear ratio and offset, limits |
| `configs/can/boards.yaml` | board facts only: bus, node id, class, frame layouts with their decode and encode rules, the firmware's own calibration. It is the only place for each board's topic names (`defaults.topics`) |

A control package sends each board's duties already signed and scaled in a `Stm32BoardCommand` (`motor1`, `motor2`),
and the board node puts them into the frame as they are. The firmware's own calibration (the wheel firmware's invert
bits and zeros) is flashed onto the board through the generated header and the `config_hash`; the board node never
applies it. The values of each owner are in [configs](../../configs/README.md#who-owns-what).

## The classes

Every board has one node, `<board>_board`, of the program that its class names: `stm32_board_node` for the STM32
classes, `odrive_axis_node` for `odrive`. The topics are `hw/<board>/state`, `command` and `health`, and
`can/<board>/rx` and `tx`.

| Class | Boards (node id, bus) | Controller | Message pair | Taken from |
|---|---|---|---|---|
| `wheel` | `fr` 1, `fl` 2, `br` 3, `bl` 4 on `can0` | STM32 Black Pill (`boards.yaml`: `stm32f401ccu`, 8 MHz) | `Stm32BoardState`, `Stm32BoardCommand` | the wheel firmware (`firmware/stm32/wheel_board`) |
| `wrist` | `wrist` 9 on `can1` | STM32 Black Pill, F401 by the firmware folder name, crystal unknown | the same | the wrist firmware |
| `base` | `base` 8 on `can1` (the firmware uses 9: not confirmed) | STM32 Black Pill, chip and crystal unknown | the same | the link base firmware |
| `odrive` | `shoulder` 6, `elbow` 7 on `can1` | ODrive, CANSimple | `OdriveAxisState`, `OdriveAxisCommand` | the ODrive's own protocol |

## Peripherals and motors

| Board | Peripherals | Motors |
|---|---|---|
| wheel | AS5600 magnetic angle sensor (12 bit), BNO055 IMU for the steering rate, two quadrature counters, two motor current sensors, two limit switches on the steering | `motor1` steering (TIM5 CH3), `motor2` drive (TIM5 CH4); PWM and direction to the motor drivers |
| wrist | two quadrature counters, two current sensors | two motors, PWM and direction each |
| base | two counters (`motor2.angle` wraps at 5000), one current sensor, two limit switches | two motors, PWM and direction each |
| ODrive | the ODrive's encoder | one motor, closed loop |

The sensor parts without a source and the motor models are listed in [hardware](README.md). The motor numbers of the
wheels are in [motors](motors.md).

## The protocol

An id is `node << 5 | type`, little endian data, 11 bits ([frames](../can/frames.md)). The layouts below are in
`configs/can/boards.yaml`, where each field is keyed by the message field it fills (`motor2.velocity`); "in" is from
the board.

| Class | Frame (type) | Direction | Bytes |
|---|---|---|---|
| wheel | `motor1_sensors` (12), `motor2_sensors` (13) | in, every 10 ms | 8 each, the [motor sensor frame](#the-motor-sensor-frame): steering, then drive |
| wheel | `motors` (9) | out, every 10 ms | 5: `motor2.duty`, `motor1.duty` int16 of 1000, sequence 1 to 255 (0 is the safe frame) |
| wheel | `heartbeat` (2), `heartbeat_reply` (6) | out, in | 2: two numbers; 8: their sum, state bits, protocol version, config hash, last sequence, overflows |
| wrist | `feedback` (2) | in, every 200 ms | 8: `motor1.angle`, `motor2.angle`, `motor1.current`, `motor2.current`, uint16 each (counts, raw ADC) |
| wrist, base | `motors` (18) | out | 4: direction byte and PWM byte of each motor; all zero is the safe frame |
| wrist, base | `heartbeat` (0), `heartbeat_reply` (1) | out, in | 2 bytes, answer of 2 bytes (wrist) or 1 byte (base) |
| base | `feedback` (2), `limit` (10) | in | 6: two angles and one current, uint16; 2: two limit switches |
| odrive | `heartbeat` (1) | in, about 10 Hz | 6: `axis_error`, `axis_state`, `procedure_result` |
| odrive | `estop` (2), `axis_state` (7), `controller_mode` (11), `input_pos` (12), `input_vel` (13) | out | CANSimple; zero velocity is the safe frame, sent only after a velocity was used |

`OdriveAxisState` also has fields for the encoder estimates; no frame of the class fills them yet.

Each command frame carries a `kind` (command, event or stop) that the driver uses for its queue order, and the heartbeat
works as [driver](../can/driver.md#heartbeats) and [manager](../can/manager.md#heartbeats) describe: the board node sends
two random numbers, the board answers with the sum, and the node publishes the verdict on `hw/<board>/health`. For
the wheel class the verdict also needs the protocol version, the `config_hash` of the launch and no `restarted` bit.

### Where the steering sensors sit

The AS5600 reads the output of the gear train, on the wheel side, and the quadrature encoder the motor (told by the
team on 2026-12-19, not measured). `backlash` in
`configs/mobility/calibration/wheels.yaml` rests on it.

### The motor sensor frame

The wheel boards speak protocol 3: they send what their sensors read, as counts, and ROS does the estimation
(`estimation/` of `rover_drive_control`). The counts are as read:
ROS applies the zero and the sensor inverts (`configs/mobility/calibration/wheels.yaml`).

| Byte | Holds | Unknown |
|---|---|---|
| 0 | bits 0 to 5: board time in ms modulo 64; bit 6 `limit1`; bit 7 `limit2` | |
| 1 | current, int8: 0.1 A per count steering, 0.25 A drive | -128 |
| 2, 3 | quadrature count, uint16, wraps | |
| 4, 5 | steering magnet angle as read, 0 to 4095 per turn | 0xFFFF (always on the drive) |
| 6, 7 | steering rate, int16 in 1/16 deg/s | -32768 (always on the drive) |

## The chain of a wheel

1. `wheel_boards` reads `mobility/effort_cmd` and publishes `hw/<w>/controls_command` (`hw/<w>/command` on a simulator,
   which has no mux).
2. `<w>_command_mux` passes it on as `hw/<w>/command`, or the Bench's `hw/<w>/bench_command` while that one is fresh.
3. `<w>_board` encodes it and publishes `can/<w>/tx`; `rover_can_bus` writes it to the wheel board.
4. The wheel board answers on the bus; `rover_can_bus` publishes `can/<w>/rx`.
5. `<w>_board` decodes it and publishes `hw/<w>/state` and `hw/<w>/health`, which `wheel_boards` reads.

`hardware.launch.py` starts the drivers, managers, board nodes, muxes and the Bench, and `mobility.launch.py domain:=real` starts `wheel_boards`
and the other controls (two launches, run both). `wheel_boards` sends nothing to a wheel whose `hw/<w>/health` is not ready. While `safety/brake` is engaged
each mux sends zero duty to its board, above the Bench and the controls; the board node knows no brake. Without the
rover, `ros2 launch rover_fakes bench.launch.py` runs the same nodes on fake wheel boards. The arm's chain is `arm_joint_control` on `arm/motor_command`, `arm_boards`, the board nodes.

## Add a board or a class

A board of a known class is an entry under `boards:` of `configs/can/boards.yaml`, and its node starts with
`hardware.launch.py boards:=<board>`. Its arm motors go into `configs/arm/boards.yaml`, its wheel settings into the
`wheel_boards` block of each target file. A new STM32 class is a class there with its frames and `messages: stm32`, plus
a control node that sends `Stm32BoardCommand`; the board node needs no change. A new ODrive board is a board of class
`odrive` plus its axis in `configs/arm/boards.yaml`. `configs_check` and `ConsistencyCheck` refuse a field that is no
message field, two fields on one byte or a missing unit.

## Not confirmed

- The link base node id: 8 in `boards.yaml`, 9 in its firmware.
- The arm motor map and signs of the wrist and base (`motors:` in `configs/arm/boards.yaml`), the ODrive zero offsets and limits.
- The chip and crystal of the wrist, base and ODrive boards. The four wheel boards read `stm32f401ccu` and 8 MHz from the firmware configuration; the other boards' bit timing assumes 16 MHz.
