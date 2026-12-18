**What and why:** the wheel boards run the steering Kalman filter on the STM32 and send only its result (`motor1.angle`) plus a drive speed the board computes itself. Move the filter to ROS, and make every STM32 board send its raw sensor readings in one generic 8 byte frame per motor: board time, limit switches, current, quadrature count, magnetic angle and rate sensor (IMU gyro). The same frame layout, the same C packing code and the same ROS decoding then serve the wheel, wrist and base classes. ROS gets lossless counts it can unwrap, filter and re-tune live, and the firmware loses its per-board filter tuning.

**Which group:** hardware (`firmware/stm32`, `rover_can_bus`, `rover_can_boards`), controls (`rover_drive_control`, `rover_drive_adapter_kit`), interfaces (`rover_msgs`), config (`rover_configs`, `configs/can`), simulation (the drive emulators), tests. `rover_msgs`, `configs` and `rover_configs` are shared areas.

**New topics or messages it needs:** no new topics. New fields appended to `Stm32MotorState` (board time, encoder, magnet, rate, with their ranges). Two new rx frames in the `wheel` class (`motor1_sensors`, `motor2_sensors`), which replace `sensors` and `limit`. Wheel protocol version 1 becomes 2.

## Contents

1. [Summary](#summary)
2. [The Kalman filter today](#the-kalman-filter-today)
3. [Today's STM32 frames](#todays-stm32-frames)
4. [Decisions](#decisions)
5. [The motor sensor frame](#the-motor-sensor-frame)
6. [Worked examples](#worked-examples)
7. [Commands, heartbeat and ids](#commands-heartbeat-and-ids)
8. [ROS message](#ros-message)
9. [The steering filter in ROS](#the-steering-filter-in-ros)
10. [Firmware plan](#firmware-plan)
11. [Bus load](#bus-load)
12. [ROS plan: files](#ros-plan-files)
13. [Stages](#stages)
14. [Tests](#tests)
15. [Rollout on the rover](#rollout-on-the-rover)
16. [Risks](#risks)
17. [Open questions](#open-questions)
18. [Out of scope](#out-of-scope)

## Summary

| Topic | Proposal |
|---|---|
| Frame | one 8 byte frame per motor, `motor1_sensors` (type 12) and `motor2_sensors` (type 13), the same layout for every STM32 class |
| Bytes | 1 status (6 bit board time in ms, 2 limit bits), 1 current, 2 quadrature count, 2 magnetic angle, 2 rate sensor |
| Quadrature | raw counts, free running `uint16`, unwrapped in ROS by the shortest step. No angle, no speed on the board |
| Magnet | AS5600 counts 0 to 4095 in a `uint16`, `0xFFFF` unknown |
| Rate | BNO055 gyro as read, 1/16 deg/s per count, `int16`, -32768 unknown |
| Current | `int8`, scale per motor in `boards.yaml` (steering 0.1 A, drive 0.25 A), -128 unknown |
| Rate on the bus | both frames every 10 ms per wheel board, sent together at the end of each I2C read sequence |
| Bus load on `can0` | 31.7 % of 500 kbit/s with 100 Hz commands (15.5 % today) |
| Filter | 2 state Kalman filter (angle, rate) in `rover_drive_control`, inside `wheel_boards`, as plain classes in a new `estimation/` folder; its noise values become live ROS parameters |
| Message | fields appended to `Stm32MotorState`, so no new message name |
| Firmware | `steer_filter.c/.h` and the board's own speed maths removed; one wheel project for the four boards, with the portable frame code shared by the wrist and base later |
| Gate | protocol version 2 in `heartbeat_reply`: a board still on version 1 is not ready and is never commanded |

## The Kalman filter today

"The KF part" here is the steering angle filter of the four wheel boards. It is not `rover_ekf` (`src/autonomy/rover_ekf`, robot_localization for the rover pose), which stays as it is.

| Part | Where | What it does |
|---|---|---|
| Filter | `firmware/stm32/Blackpill_Wheel_Node_{1,FL,BR,BL}_F401/Core/Src/steer_filter.c` and `Core/Inc/steer_filter.h` (the same files in the F411 copies `Blackpill_Wheel_Node_{1,FL,BR,BL}`) | 2 state filter: angle `theta` (AS5600 counts, 0 to 4096) and rate `omega` (counts/s). Predict at most once per ms with `F = [[1, dt], [0, 1 - dt/0.15]]`; `q_theta` and `q_omega` are added once per predict step |
| Its inputs | `Core/Src/mobility_peripherals.c` | AS5600 angle (I2C, every 10 ms, update H = [1 0]); BNO055 `GYR_DATA_X` (register 0x14, 16 counts per deg/s, update H = [0 1], only while SYS_STATUS is 5); TIM3 steering quadrature (unwrapped through an `int16` step, scaled 4096/16128, update H = [1 0] once per predict) |
| Its rules | `steer_filter.h` | starts from the first magnet reading; restarts after 200 ms without one; quad not fused after 3 s without a count change; quad and magnet more than 114 counts (10 deg) apart re-anchors the quad and holds a fault for 1 s |
| Tuning | `Core/Inc/board_config.h` of each project (hand placeholder, `BOARD_PLACEHOLDER 1`) | `STEER_FILTER_Q_THETA` 424.97, `Q_OMEGA` 4249.72, `R_QUAD` 1.0 on all four; `R_MAG` and `R_GYRO` per wheel (fr 14.07 / 1.02, fl 1.92 / 1.05, br 0.63 / 0.97, bl 12.56 / 0.96, from `firmware/stm32/WHEEL_FIRMWARE_CONTEXT.md`). None of these values is in `configs/` on main |
| Output | `steer_angle_e4_rad()` | filtered angle, sign by `INVERT_STEER_SENSOR`, minus `STEER_ZERO`, wrapped to -pi..pi, sent as `motor1.angle` (int16, 0.0001 rad). Also used by the 130 deg software steering limit on the board |
| Fault | `heartbeat_reply.state` bit 4 | `filter_fault`: filter not valid, or a slip in the last second |
| Host test | `steer_filter_host_test.c` in each F401 project | 8 cases, built with gcc on a PC |
| Test rig | `firmware/stm32/stm32_fl_kf_test_kf_F411` (with `calib_flash.c`) | the rig the filter was ported from; not flashed on the rover |

The drive speed is also computed on the board: `drive_omega_update()` turns the TIM2 count change into rad/s with `DRIVE_COUNTS_PER_MOTOR_REV` 28 and `DRIVE_GEAR_RATIO` 377.22, so a lost frame loses wheel distance.

On the ROS side `wheel_boards` (`src/controls/mobility/rover_drive_control/rover_drive_control/boards/`) takes these values: `WheelTrack` integrates `motor2.velocity` into the wheel angle, and `RateWindow` takes the steering rate as the change of `motor1.angle` over `steer_rate_window` (0.04 s). `module_health()` maps `filter_fault` to `MAG_OK` and `IMU_OK` of `WheelModuleState`.

## Today's STM32 frames

From `configs/can/boards.yaml` and the firmware that packs them. Id = `node << 5 | type`, little endian, both buses at 500 kbit/s (`configs/can/buses.yaml`).

| Class | Frame (type) | Dir | Bytes | Content | Period |
|---|---|---|---|---|---|
| wheel | `sensors` (4) | rx | 8 | `motor2.current`, `motor1.current` int16 x 0.01 A; `motor2.velocity` int16 x 0.001 rad/s; `motor1.angle` int16 x 0.0001 rad (filtered); -32768 unknown | 20 ms |
| wheel | `limit` (10) | rx | 2 | `motor1.limit1`, `motor1.limit2` | on change |
| wheel | `heartbeat_reply` (6) | rx | 8 | sum, state bits, protocol version 1, config hash, last sequence, overflows | per request |
| wheel | `motors` (9) | tx | 5 | `motor2.duty`, `motor1.duty` int16 of 1000, sequence 1 to 255 | 10 ms |
| wheel | `heartbeat` (2) | tx | 2 | two numbers | 100 ms |
| wrist | `feedback` (2) | rx | 8 | two quadrature counts, two raw 12 bit ADC currents, uint16 | 200 ms |
| base | `feedback` (2) | rx | 6 | two counts (`motor2.angle` wraps at 5000), one raw current, uint16 | 10 ms |
| base | `limit` (10) | rx | 2 | `motor1.limit1`, `motor2.limit2` | on change |
| wrist, base | `motors` (18), `heartbeat` (0), `heartbeat_reply` (1) | tx, tx, rx | 4, 2, 2 or 1 | direction and PWM byte per motor; two numbers; the sum | |

Both motors share one frame today, each class has its own layout, and the wheel frame mixes one filtered value, one board computed speed and two currents. The ODrive class keeps CANSimple and is not touched.

Hardware the layout has to carry, as far as the repository says:

| Sensor | Fact | Source |
|---|---|---|
| AS5600 | 12 bit absolute angle, 4096 counts per turn, on the steering | `rover_motors.yaml` `encoders.steer_mag_counts_per_rev`, `steer_filter.h` |
| BNO055 | gyro X, 16 counts per deg/s; read for the steering rate | `mobility_peripherals.h` `BNO_GYRO_DPS_PER_LSB`, `docs/hardware/boards.md` |
| Steering quadrature | TIM3, x4 encoder mode, 16 bit (`Period` 65535), 16128 counts per steering turn | `.ioc`, `main.c`, `rover_motors.yaml` |
| Drive quadrature | TIM2, x4 encoder mode, configured 16 bit (`Period` 65535), 10562 counts per wheel turn | `.ioc`, `main.c`, `rover_motors.yaml` |
| Current | ADC1 12 bit, PB0 steering, PB1 drive, circular DMA; sensor part unknown | `main.c`, `docs/hardware/README.md` |
| Limit switches | PB2, PB10 on the steering, EXTI, high is pressed | `WHEEL_FIRMWARE_CONTEXT.md` |
| Speeds | drive no load 5.3 rad/s at the wheel; steering no load 1.63 rad/s | `docs/hardware/motors.md` |
| Currents | drive: 1.3 A no load, 11 A rated, 60 A stall at 24 V; steering: 2.5 A rated, stall about 12.6 A (estimate) | `docs/hardware/motors.md` |

## Decisions

| # | Topic | Choice | Reason |
|---|---|---|---|
| D1 | One frame per motor, or one frame with a motor index bit | **two frame types**, `motor1_sensors` and `motor2_sensors` | The codec keys every field by the message field it fills (`motor1.encoder`), so separate types need no new decoder rule. Each frame keeps its own MCP2515 mailbox on the board, so one never replaces the other. An index bit would need a field that switches the target of the other fields, and both frames would share one id |
| D2 | Quadrature as counts or as an angle | **counts**, the timer's own `uint16` | Integer counts lose nothing. A lost frame loses no distance: the next count still holds it. Counts per turn and gear ratios stay in ROS (`rover_motors.yaml` `encoders`), the one home of those numbers. ROS unwraps by the shortest step: safe while the true change between two received frames stays under 32768 counts, which is 3.68 s at the drive's no load speed (8909 counts/s) and 7.83 s at the steering's (4184 counts/s). One byte would carry 89 drive counts per 10 ms frame, but a single lost frame at full speed would already alias |
| D3 | Magnet | 12 bit counts in a `uint16`, `0xFFFF` unknown | The AS5600 gives 12 bits; the four spare bits make a clear unknown marker. 1.53 mrad (0.088 deg) per count |
| D4 | Rate sensor | BNO055 gyro as read, `int16`, scale 1/16 deg/s = 0.00109083 rad/s per count in `boards.yaml` | The steering's no load 1.63 rad/s is 1494 counts, far inside `int16`. One axis is all the steering filter uses; the other IMU data gets its own frame only when a consumer needs it |
| D5 | Current | `int8`, the board's calibrated amperes, scale per motor in `boards.yaml`: steering 0.1 A (plus or minus 12.7 A), drive 0.25 A (plus or minus 31.75 A); -128 unknown | One byte, signed for a bidirectional sensor. The drive's 60 A stall clips at 31.75 A, its 11 A rated current reads to 0.25 A |
| D6 | Time | 6 bit board time (ms modulo 64) in byte 0 | The filter needs the real time between samples. The kernel receive stamp carries the Pi's SPI and interrupt delay; the board's millisecond clock does not. 64 ms wraps are resolved with the receive stamp, which is good to well under 32 ms |
| D7 | Limit switches | 2 bits in byte 0 of every frame; the `limit` frame (type 10) is removed | A switch state that rides every 10 ms frame survives a lost frame. The board still stops the motor itself on the switch |
| D8 | Board calibration | stays on the board: steering zero and sensor inverts are applied in count space, current offset and scale give amperes | `docs/hardware/boards.md` keeps the firmware's calibration on the board, and the 130 deg software limit needs the zero there. Open question 3 |
| D9 | Filter location | `wheel_boards` in `rover_drive_control`, logic in plain classes under a new `estimation/` folder | `wheel_boards` owns the mobility physics (`docs/hardware/boards.md`). Inside it the filter adds no topic hop, and every target (real, Gazebo, Unity, mock) runs the same filter |
| D10 | Message | append fields to `Stm32MotorState` | `rover_msgs` is append only; appending breaks nothing. Open question 6 |
| D11 | Command frame | `motors` (type 9, 5 bytes) unchanged | Both duties in one frame are applied together under one sequence and one timeout (rules F1 to F5 of `docs/hardware/board-firmware.md`) |
| D12 | Rates | both sensor frames every 10 ms (`settings.board_period` 0.02 becomes 0.01) | The control loop and the commands run at 100 Hz (`update_rate` in `configs/mobility/targets/real_drive.yaml`); the I2C sequence already runs every 10 ms |

## The motor sensor frame

One layout for every motor of every STM32 class. A class lists in `boards.yaml` only the fields its motor has; the board fills the bytes of a missing sensor with the unknown marker.

```
byte   7  6  5  4  3  2  1  0
  0   L2 L1 [ board time, ms mod 64 ]    status
  1   [ current, int8, -128 unknown  ]
  2   [ encoder count, low byte      ]   uint16, wraps at 65536
  3   [ encoder count, high byte     ]
  4   [ magnet angle, low byte       ]   uint16, 0..4095, 0xFFFF unknown
  5   [ 0  0  0  0 | angle bits 11..8]
  6   [ rate, low byte               ]   int16, -32768 unknown
  7   [ rate, high byte              ]
```

| Byte | Bits | Field | Type | Scale and unit | Range | Unknown |
|---|---|---|---|---|---|---|
| 0 | 0 to 5 | `board_time` | uint8, mask 0x3F | 1 ms | 0 to 63, wraps | none |
| 0 | 6 | `limit1` | uint8, mask 0x40 | pressed | 0, 1 | none |
| 0 | 7 | `limit2` | uint8, mask 0x80 | pressed | 0, 1 | none |
| 1 | all | `current` | int8 | per motor: 0.1 A or 0.25 A | -127 to 127 | -128 |
| 2, 3 | all | `encoder` | uint16 | count | 0 to 65535, wraps | none (left out of a class that has no encoder) |
| 4, 5 | 0 to 11 | `magnet` | uint16 | count, 4096 per turn | 0 to 4095, wraps | 65535 |
| 6, 7 | all | `rate` | int16 | 0.00109083078 rad/s (1/16 deg/s) | plus or minus 35.7 rad/s | -32768 |
| total | | | | | 8 bytes | |

The C side, shared by every board (no HAL, so it builds on a PC):

```c
typedef struct {
    uint8_t board_time;   // HAL_GetTick() at the sample, & 0x3F
    bool limit1, limit2;  // end stops of direction 0 and 1, true: pressed
    int8_t current;       // A / <MOTOR>_SENSORS_CURRENT_SCALE, rounded, clamped to +-127; -128: unknown
    uint16_t encoder;     // timer count, sign by the invert bit, wraps at 65536
    uint16_t magnet;      // 0..4095 after zero and invert; 0xFFFF: unknown
    int16_t rate;         // gyro counts (1/16 deg/s), sign as the magnet; -32768: unknown
} MotorSample;

void motor_frame_pack(const MotorSample *s, uint8_t out[8]);
// out[0] = (s->board_time & 0x3F) | (s->limit1 << 6) | (s->limit2 << 7);
// out[1] = (uint8_t)s->current;
// out[2..3] = s->encoder, out[4..5] = s->magnet, out[6..7] = (uint16_t)s->rate, little endian
```

The `boards.yaml` rules of the wheel class:

```yaml
      motor1_sensors:             # steering: TIM3 quadrature, AS5600, BNO055 gyro X, PB0 current
        direction: rx
        type: 12
        length: 8
        period: 0.01
        fields:
          motor1.board_time: {offset: 0, type: uint8, mask: 0x3F, range: 64, unit: ms}
          motor1.limit1: {offset: 0, type: uint8, mask: 0x40, unit: pressed}   # PB2, blocks direction 0
          motor1.limit2: {offset: 0, type: uint8, mask: 0x80, unit: pressed}   # PB10, blocks direction 1
          motor1.current: {offset: 1, type: int8, scale: 0.1, invalid: -128, unit: A}
          motor1.encoder: {offset: 2, type: uint16, range: 65536, unit: count}
          motor1.magnet: {offset: 4, type: uint16, invalid: 65535, range: 4096, unit: count}
          motor1.rate: {offset: 6, type: int16, scale: 0.00109083078, invalid: -32768, unit: rad/s}
      motor2_sensors:             # drive: TIM2 quadrature, PB1 current; bytes 4 to 7 carry the unknown markers
        direction: rx
        type: 13
        length: 8
        period: 0.01
        fields:
          motor2.board_time: {offset: 0, type: uint8, mask: 0x3F, range: 64, unit: ms}
          motor2.current: {offset: 1, type: int8, scale: 0.25, invalid: -128, unit: A}
          motor2.encoder: {offset: 2, type: uint16, range: 65536, unit: count}
```

What the codec needs for this, all small and generic:

| Change | Where |
|---|---|
| `mask` becomes a field key of `boards.yaml`; a masked value is shifted down by the mask's lowest set bit, both ways, and encoding ORs into the byte | `board_layers.py` `FIELD`, `class_frames.py`, `board_node_parameters.py`, `model.py` `FieldLayout`; `rover_can_bus` `codec.cpp` `decode` and `encode`; `rover_can_boards` `board_parameters.cpp` |
| Two fields may share a byte when their masks share no bit | `board_rule_check.py` `_byte_problems`, `consistency.py` |
| `invalid` is compared after the mask in both languages (C++ masks first today, Python compares first) | `model.py` `read`, `frame_decoder_logic.cpp` |
| `range` is allowed on any count field, not only `.angle` | `board_rule_check.py` |

No class uses `mask` today (`configs/` has none), so the shift changes no existing frame.

## Worked examples

**A. Steering frame:** board time 37 ms, limit2 pressed, 1.5 A, encoder 40000, magnet 1024 counts, rate 0.5 rad/s.

| Byte | Value | Working |
|---|---|---|
| 0 | `A5` | 37 = 0x25, plus bit 7 (0x80) |
| 1 | `0F` | 1.5 / 0.1 = 15 |
| 2, 3 | `40 9C` | 40000 = 0x9C40 |
| 4, 5 | `00 04` | 1024 = 0x0400 |
| 6, 7 | `CA 01` | 0.5 / 0.00109083 = 458.37, rounded 458 = 0x01CA |

Frame `A5 0F 40 9C 00 04 CA 01`, id `0x02C` on fr (node 1). Decoded: board time 37, limit1 0, limit2 1, current 1.5 A, encoder 40000, magnet 1024 counts (1024 x 2 pi / 4096 = 1.5708 rad, 90 deg from the zero), rate 458 x 0.00109083 = 0.4996 rad/s.

**B. Drive frame:** board time 38 ms, -7.25 A, encoder 65530, no magnet, no rate.

Frame `26 E3 FA FF FF FF 00 80`: 38 = 0x26; -7.25 / 0.25 = -29 = 0xE3; 65530 = 0xFFFA; magnet 0xFFFF and rate 0x8000 are the unknown markers (the class does not read them for motor 2).

**C. The next drive frame, 10 ms later:** `30 E4 52 00 FF FF 00 80`. Board time 0x30 = 48, current 0xE4 = -28, so -7.0 A, encoder 0x0052 = 82.

- Count step: (82 - 65530) mod 65536 = 88 counts, positive.
- Time step: (48 - 38) mod 64 = 10 ms.
- Wheel speed: 88 / 10562 x 2 pi / 0.010 s = 5.235 rad/s (0.785 m/s on the 0.15 m wheel).

**D. Board time wrap:** 58, then 4: (4 - 58) mod 64 = 10 ms.

These four frames go into the codec tests (`test_frame_decoder.cpp`, `frame_examples.yaml`), the firmware host test and `src/tests/support/board_cases/wheel.yaml`.

## Commands, heartbeat and ids

| Item | Change |
|---|---|
| `motors` (9) | none: `int16` duty of 1000 per motor, sequence 1 to 255, safe frame all zero, `timeout` 0.2 s |
| F3 stale count | `motors.timeout / settings.board_period` = 0.2 / 0.01 = 20 board cycles (10 today) |
| `heartbeat_reply` | `protocol_version` 2; the `ready.protocol` rule equals 2 |
| state bit 4 | `filter_fault` becomes `magnet_lost`: no AS5600 reading for 200 ms. Used for the board log and the dump; `wheel_boards` judges the magnet from the field itself |
| `sensors` (4), `limit` (10) | removed from the class. A board still on version 1 sends type 4, which the board node does not list and ignores |
| `settings` | `board_period` 0.01; `drive_counts_per_motor_rev` and `gear_ratio_key` removed (the board no longer turns counts into speed) |
| Ids | type 12 and 13: fr `0x02C`, `0x02D`; fl `0x04C`, `0x04D`; br `0x06C`, `0x06D`; bl `0x08C`, `0x08D`. Types 12 and 13 are free in every STM32 class |

## ROS message

Appended to `src/interfaces/rover_msgs/msg/Stm32MotorState.msg`:

```
# The generic motor sensor frame (motor1_sensors, motor2_sensors). Counts as the board sends them.
float64 board_time              # ms on the board's clock at the sample, modulo board_time_range; NaN: not sent
float64 board_time_range        # 64; NaN: not sent
float64 encoder                 # quadrature count, 0 to encoder_range - 1; NaN: not sent
float64 encoder_range           # 65536; NaN: not sent
float64 magnet                  # magnetic angle in counts from the board's zero, 0 to magnet_range - 1; NaN: not sent
float64 magnet_range            # counts per turn, 4096; NaN: not sent
float64 rate                    # rate sensor on this motor's joint (wheel: BNO055 gyro), rad/s; NaN: not sent
```

- `stamp` stays the kernel receive time and is set by any of these fields too.
- `angle`, `angle_range` and `velocity` stay for the wrist and base until they move to the generic frame; the wheel class fills them no more.
- `Stm32Fields` (`rover_can_boards`) gets the new names in `set_motor`, `blank_state` and `state_names`; `board_messages.py` `MOTOR_STATE` lists them.
- The board node keeps publishing one `Stm32BoardState` per decoded frame, so a wheel board gives two states per 10 ms.
- `BoardHeartbeat.msg`: the comment that names `filter_fault` names `magnet_lost` (comment only).

## The steering filter in ROS

```
hw/<w>/state (Stm32BoardState, 200 per s per wheel)
   |
   v
wheel_boards
   WheelTrack (per wheel)
     BoardClock    board_time + receive stamp -> sample time on the node clock
     CountUnwrap   encoder counts -> continuous counts (one for steering, one for drive)
     SteerFilter   magnet + steering counts + rate -> angle, rate, variance
     DriveCounter  drive counts -> wheel angle, wheel speed
   |
   v
mobility/wheel_feedback (WheelFeedback): steer_position, steer_velocity, steer_position_variance,
                                          drive_position, drive_velocity, MAG_OK, IMU_OK
```

New folder `src/controls/mobility/rover_drive_control/rover_drive_control/estimation/`, plain classes, settings in frozen dataclasses:

| Class | Holds | Notes |
|---|---|---|
| `BoardClock` | the board's clock against the node clock | unwraps the 6 bit board time to the value nearest the receive stamp minus the current offset; the offset is the smallest (receive stamp - board time) over a window, so the sample time carries no bus or SPI delay |
| `CountUnwrap` | one continuous count | adds the shortest signed step modulo its range; a gap longer than `max_gap` restarts it. Never reduce counts modulo counts per turn: 65536 is no multiple of 16128 (`firmware/stm32/autocal_calibration_issues.md`) |
| `SteerFilter`, `SteerFilterNoise` | angle and rate with covariance | the model of `steer_filter.c` in rad: predict with `F = [[1, dt], [0, 1 - dt / motor_time_constant]]`, then the magnet, steering count and rate updates of one frame, all taken at the same sample time. Seeds from the first magnet reading, restarts after `magnet_timeout`, re-anchors the counts after a `slip_limit` disagreement, skips the counts after `encoder_stall` |
| `DriveCounter` | wheel angle and speed | angle = counts x 2 pi / `drive_ticks_per_rev`; speed over `drive_rate_window` of board time |

Parameters, live in the `wheel_boards` block of `configs/mobility/targets/real_drive.yaml` and the simulator files, in rad units:

| Parameter | Default | From the firmware value |
|---|---|---|
| `steer_filter.motor_time_constant` | 0.15 s | `STEER_FILTER_T_MOTOR` |
| `steer_filter.q_angle` | 1.0 rad^2/s | 424.97 count^2 per 1 ms step x (2 pi / 4096)^2 = 0.001 rad^2 per ms |
| `steer_filter.q_rate` | 10.0 (rad/s)^2/s | 4249.72 x (2 pi / 4096)^2 = 0.01 per ms |
| `steer_filter.r_encoder` | 2.353e-6 rad^2 | `R_QUAD` 1.0 count^2; fused at 100 Hz now, not 1 kHz, so to be re-measured |
| `wheels.<w>.steer_filter.r_magnet` | fr 3.311e-5, fl 4.518e-6, br 1.482e-6, bl 2.955e-5 rad^2 | `R_MAG` x 2.353e-6 |
| `wheels.<w>.steer_filter.r_rate` | fr 2.400e-6, fl 2.471e-6, br 2.283e-6, bl 2.259e-6 (rad/s)^2 | `R_GYRO` x 2.353e-6 |
| `steer_filter.slip_limit` | 0.1745 rad | 114 counts, 10 deg |
| `steer_filter.magnet_timeout` | 0.2 s | `STEER_FILTER_MAG_TIMEOUT_MS` |
| `steer_filter.encoder_stall` | 3.0 s | `STEER_FILTER_QUAD_STALL_MS` |
| `drive_rate_window` | 0.04 s | new: one count per 40 ms is 0.0149 rad/s |

The firmware adds Q once per 1 ms predict, so the ROS filter takes Q as a rate and multiplies by the real step. Counts per turn come from `rover_description/config/rover_motors.yaml` `encoders` (`steer_mag_counts_per_rev`, `steer_quad_counts_per_rev`, `drive_ticks_per_rev`) through `RoverValues`. `steer_rate_window` goes once nothing reads it.

Ownership stays as `docs/hardware/boards.md` sets it: the board node decodes with the protocol's scaling only; `wheel_boards` owns the filter, the sample times, the health of each sensor and the feedback. `MAG_OK` holds while the magnet field is known and fresher than `magnet_timeout`; `IMU_OK` likewise for `rate`.

Simulators: `WheelBoardEmulator` (`rover_drive_adapter_kit/emulation/wheel_board_emulator.py`) fills the new fields from the simulated joints: `motor1.magnet` from the steering angle, `motor1.encoder` and `motor2.encoder` from the joint angles (counts modulo 65536), `motor1.rate` from the steering rate, `board_time` from the sim clock. Optional noise parameters (default 0) let the simulators exercise the filter. Gazebo and Unity (`gazebo_drive_node.py`, `unity_drive_node.py`) inherit it and need only their settings files.

## Firmware plan

| Item | Change |
|---|---|
| Project | the four F401 projects have byte-identical `Core/` trees apart from `board_config.h` (`WHEEL_FIRMWARE_CONTEXT.md`). By the firmware layout rule (`code:structure`, its firmware reference: boards that differ only in an id share one project), make one project `firmware/stm32/wheel_board/` from `Blackpill_Wheel_Node_FL_F401`, with the board chosen at build time, a `board.yaml` and the four board tests (`src/tests/ros2/firmware/README.md`) |
| Shared code | portable frame code in plain C under a shared folder (name in open question 7): `motor_frame.c/.h` (pack, and unpack for tests), the `motors` command rules F1 to F5, the heartbeat reply. The wrist and base projects use the same files when they move |
| Removed | `steer_filter.c/.h`, `steer_filter_host_test.c`, `steer_init`, `steer_poll`, `drive_omega_update`, `steer_angle_e4_rad`, `CAN_Send_Sensors`, the `limit` frame send, `STEER_FILTER_*`, `DRIVE_COUNTS_PER_MOTOR_REV`, `DRIVE_GEAR_RATIO`, `SENSORS_*`, `LIMIT_*` |
| Kept | limit switch EXTI stop, the 130 deg software limit (now on the zeroed magnet angle; while the magnet is unknown it cannot act, as today), heartbeat, F1 to F5, CAN health check and recovery, the I2C sequencer, watchdog |
| Sampling | at the end of each I2C sequence (every 10 ms): latch TIM3 and TIM2, `HAL_GetTick()`, both ADC values and the limit pins, take the AS5600 angle and BNO055 rate of that sequence, pack both frames |
| Sending | `motor1_sensors` through TXB0, `motor2_sensors` through TXB1, each replacing its own unsent frame; event frames (replies, sensor check) through TXB2 alone |
| Calibration | in integer counts: magnet = (raw - zero) mod 4096, mirrored when `INVERT_STEER_SENSOR`; the rate takes the same sign; encoders negated when their invert bit is set; current = (ADC - offset) x scale / frame scale, -128 while the scale is 0 |
| Header | `rover_configs write_board_header` writes `MOTOR1_SENSORS_TYPE` 12, `MOTOR2_SENSORS_TYPE` 13, `*_LENGTH` 8, `MOTOR1_SENSORS_CURRENT_SCALE`, `MOTOR2_SENSORS_CURRENT_SCALE`, `BOARD_PERIOD_MS` 10, `PROTOCOL_VERSION` 2, `STATE_BIT_MAGNET_LOST` 4 |
| F411 copies | `Blackpill_Wheel_Node_{1,FL,BR,BL}` carry the same `Core/`. `boards.yaml` names `stm32f401ccu` for all four wheels; the F411 build is open question 8 |
| Test rig | `stm32_fl_kf_test_kf_F411` stays as imported |
| After acceptance | the eight old wheel folders and their lines in `firmware/stm32/imported.txt` are removed, and `WHEEL_FIRMWARE_CONTEXT.md` describes the new project or goes |

Each change follows `firmware:stm32-change`: portable code first with host tests, `cppcheck`, the review scan, a build of the project, then a bench test by a person.

## Bus load

Worst case bits of a standard data frame with n data bytes, stuffing and the 3 bit gap included: `8n + 47 + floor((33 + 8n) / 4)`. That is 135 bits for 8 bytes, 115 for 6, 105 for 5, 95 for 4, 75 for 2.

`can0`, per wheel board:

| Frame | Bytes | Bits | Per s | bit/s |
|---|---|---|---|---|
| `motor1_sensors` | 8 | 135 | 100 | 13,500 |
| `motor2_sensors` | 8 | 135 | 100 | 13,500 |
| `motors` | 5 | 105 | 100 | 10,500 |
| `heartbeat` | 2 | 75 | 10 | 750 |
| `heartbeat_reply` | 8 | 135 | 10 | 1,350 |
| one board | | | | 39,600 |

| `can0` total | bit/s | Share of 500 kbit/s |
|---|---|---|
| proposed, 4 boards | 158,400 | 31.7 % |
| proposed, commands at the 125 Hz the 8 ms `min_send_interval` allows | 168,900 | 33.8 % |
| today (`sensors` at 50 Hz, commands at 100 Hz) | 77,400 | 15.5 % |

At 1 Mbit/s the proposed load would be 15.8 %. The Pi receives 840 frames/s on `can0` (800 sensor frames, 40 replies).

`can1`, once the wrist and base use the generic frames (base at 100 Hz, wrist at 50 Hz, arm commands at 50 Hz by `configs/arm/nodes/joint.yaml` `update_rate`): base 27,000 + wrist 13,500 + their `motors` frames 10,500 + ODrive commands (8 bytes, 2 axes) 13,500 + ODrive heartbeats (6 bytes, 10 Hz) 2,300 + STM32 heartbeats 1,500 + replies 2,700 = 71,000 bit/s, 14.2 %.

## ROS plan: files

| Package or area | Files | Change |
|---|---|---|
| `rover_msgs` | `msg/Stm32MotorState.msg`, `msg/BoardHeartbeat.msg` | appended fields; comment |
| `rover_can_bus` | `include/rover_can_bus/codec/codec.hpp`, `src/codec/codec.cpp` | mask shift and OR encoding |
| `rover_can_boards` | `src/stm32/stm32_fields_logic.cpp`, `include/rover_can_boards/stm32/stm32_fields.hpp`, `src/codec/frame_decoder_logic.cpp`, `src/codec/frame_encoder_logic.cpp`, `src/board/board_parameters.cpp`, `README.md` | new fields, mask from parameters, invalid after mask |
| `rover_configs` | `board_layers.py`, `class_frames.py`, `board_node_parameters.py`, `board_rule_check.py`, `board_messages.py`, `consistency.py`, `model.py`, `wheel_boards/config_loader.py` (`FRAMES`, `STATE_BITS`), `wheel_boards/header_writer.py`, `wheel_boards/board_config.py` | mask and bit rules, the new frames, header names |
| `configs` | `can/boards.yaml` (class `wheel`), `mobility/targets/real_drive.yaml` | new frames and settings; filter parameters |
| `rover_drive_control` | `boards/wheel_track.py`, `boards/wheel_boards_node.py`, `boards/wheel_parameters.py`, new `estimation/`, `README.md`; `contract.yaml` stays | the filter and its parameters |
| `rover_drive_adapter_kit` | `emulation/wheel_board_emulator.py`, `README.md` | raw fields |
| simulation | `src/simulation/rover_gazebo/config/gazebo_drive.yaml`, `src/simulation/rover_unity/config/unity_drive.yaml` | filter parameters, emulator noise |
| fakes | `src/tests/support/rover_fakes/rover_fakes/wheels/wheel_board.py`, `src/tests/support/fakes/wheel_frames.py`, `firmware_boards.py`, `wheel_boards_rig.py` | pack the new frames like the firmware |
| test data | `src/tests/support/board_cases/wheel.yaml`, `chains.yaml`, `src/tests/support/snapshots/parameters/{fr,fl,br,bl}_board.yaml`, `can_supervisor.yaml`, `can_manager_can0.yaml`, `src/tests/unit/config/rover_configs/frame_examples.yaml` | new frames and examples A to D |
| docs | `docs/hardware/boards.md`, `docs/hardware/board-firmware.md` (F3 count 20, steering zero section), `docs/can/frames.md` (mask), `docs/can/boards/main.tex` and `docs/can/rover_can_boards_architecture.pdf`, `firmware/stm32/README.md` | describe the new frames and where the filter runs |
| skills | `.claude/skills/firmware/skills/can-protocol/SKILL.md` | bit fields: compare mask and shift by hand too |

## Stages

Stacked branches `wheel-sensors/<n>-<name>`, one pull request each. Stages 1 to 4 change nothing on the running rover.

| # | Branch | Content | Done when |
|---|---|---|---|
| 1 | `1-bit-fields` | mask key, shift, shared bytes, invalid after mask, `range` on counts | existing snapshots unchanged; examples A to D decode and encode in C++ and Python |
| 2 | `2-motor-fields` | `Stm32MotorState` fields, `Stm32Fields`, `board_messages.py` | `test_fields.cpp` sets and blanks every new field; no class fills them yet |
| 3 | `3-steer-filter` | `estimation/` classes and their unit tests | the 8 cases of `steer_filter_host_test.c` pass against `SteerFilter`; unwrap, clock and drive tests pass |
| 4 | `4-board-frames-c` | shared portable C, host tests, `wheel_board` project with `board.yaml` and the four board tests | `board_runner.py` passes settings, frames and talk for `wheel_board`; the build test compiles it in CI |
| 5 | `5-wheel-protocol-2` | `boards.yaml` wheel class version 2, header writer, `wheel_boards` on the filter, emulator, fakes, cases, snapshots, sim settings | ROS 2 chain tests and the simulators drive on the new frames; merged together with the flash of all four boards |
| 6 | `6-docs` | docs, PDF, READMEs, skill | the docs describe only the new frames |
| 7 | `7-arm-boards` | wrist and base on the generic frames (firmware and class), heartbeat reply of 8 bytes | by its own issue, after the wheels run |

## Tests

All run in CI; the laptop runs none.

| Level | What |
|---|---|
| unit, C++ | `src/tests/unit/hardware/can_bus/rover_can_boards/test_frame_decoder.cpp`, `test_frame_encoder.cpp`, `test_fields.cpp`, `test_board_parameter_table.cpp`: masks, shared bytes, examples A to D, unknown markers |
| unit, Python | `src/tests/unit/config/rover_configs/test_consistency.py`, `test_board_node_parameters.py`, `test_wheel_boards.py`, `test_rover_configs.py`; `src/tests/unit/controls/mobility/rover_drive_control/test_wheel_track.py` and new tests for each `estimation/` class (wraps of both counts and of the board time, lost frames, gaps, a 65536 wrap during steering, slip re-anchor, magnet loss restart) |
| ROS 2 | `src/tests/ros2/hardware/can_bus/rover_can_boards/test_boards_chain.py`, `src/tests/ros2/controls/mobility/rover_drive_control/test_wheel_boards_chain.py`, `src/tests/ros2/controls/mobility/rover_drive_adapter_kit/test_wheel_board_emulator.py`, `src/tests/ros2/support/rover_fakes/test_fake_wheels.py`, the Gazebo and Unity adapter tests |
| firmware | host tests of `motor_frame.c` with the bytes of examples A to D; the four board tests of `wheel_board` |
| bench, by a person | `candump can0` shows ids `0x02C` and `0x02D` (fr) every 10 ms; turning the steering by hand moves `motor1.magnet` and `motor1.encoder` the same way and `motor1.rate` has the sign of the motion; a pressed switch sets its bit; the checks of `docs/hardware/board-firmware.md` still pass |

## Rollout on the rover

1. Stages 1 to 4 merge while the rover keeps running the current firmware.
2. Bench: one board with the new firmware on a stand, wheel off the ground, against a stage 5 build. Then the other three.
3. Rover: one session, the brake engaged and the wheels lifted. Flash all four boards, deploy the stage 5 commit, check `rover can status` and `ready` on all four `hw/<w>/health`, then the drive checks of `docs/hardware/board-firmware.md`.
4. Rollback: the previous hex files of the four boards and the previous `main` commit, kept together.

A mismatched pair stays safe at every step. A board on protocol 1 under the new ROS side is not ready, so `wheel_boards` never commands it and `mobility/state` names it. A board on protocol 2 under the old ROS side fails `equals: 1` the same way.

## Risks

| Risk | Effect | Action |
|---|---|---|
| The Pi's MCP2515 on SPI loses frames at 840 frames/s | gaps in the samples | watch overruns in `CanBusStats` and `ip -s link show can0` on the bench; fall back to `motor2_sensors` at 50 Hz |
| 800 `Stm32BoardState` per s into the Python `wheel_boards` | CPU on the Pi 5 | measure; the board node could skip the state of a frame that changes nothing, as a later change |
| Counts reduced modulo counts per turn | angle jumps of 1024 counts (22.9 deg) at each 65536 wrap, as on the test rig | `CountUnwrap` only; a unit test crosses the wrap |
| Filter tuned for 1 kHz quad updates | angle too smooth or too noisy at 100 Hz | re-measure Q and R from a bag of `hw/<w>/state`; the parameters are live |
| Software limit on the raw magnet | a noisier backstop | the magnet noise is a few counts (`R_MAG` up to 14 count^2, about 0.3 deg); the switches still stop the steering |
| Magnet bit (AS5600 STATUS MD) not checked | a missing magnet still reads as an angle | as today; open question 9 |
| `board_config.h` is a hand placeholder (`BOARD_PLACEHOLDER 1`) | the `configuration` ready rule compares the board's `CONFIG_HASH` with the launch's hash, which changes with the new frames; a hand-written hash agrees only if it is set by hand (how the boards pass it today is unverified) | generate the header; the writer refuses while `boards.yaml` holds `to_be_confirmed`; open question 10 |

## Open questions

| # | Question | Default until answered |
|---|---|---|
| 1 | Current sensor part, range and direction on the wheel boards | `int8`, 0.1 A steering, 0.25 A drive, signed |
| 2 | BNO055 axis and sign against the steering (X is read today; the gyro sign check is still open in `WHEEL_FIRMWARE_CONTEXT.md`) | X, the same sign as the magnet after the invert |
| 3 | Do steering zero and sensor inverts stay on the board, or move to the filter's live ROS parameters? | stay on the board (D8) |
| 4 | Rate of each sensor frame | 100 Hz both |
| 5 | Do the wrist and base take the whole wheel protocol (8 byte reply, sequence, 5 byte `motors`)? | yes, in stage 7 |
| 6 | Append to `Stm32MotorState`, or a new message pair without `angle` and `velocity` once the wrist and base move? | append now; decide in stage 7 |
| 7 | Name and place of the shared portable C folder under `firmware/stm32/` | one folder per job, linked into each project and listed in each `board.yaml` |
| 8 | Are F411 wheel boards still used? | F401 only |
| 9 | Send the magnet as unknown when the AS5600 reports no magnet? | not now, as today |
| 10 | When can `board_config.h` be generated from `configs/` so the config hash gate works? | protocol version gate only, until then |
| 11 | Drive speed by a window or by its own filter | 0.04 s window |
| 12 | Keep a separate limit event frame for the fastest report? | no: 10 ms bits; the board stops the motor itself |

## Out of scope

- ODrive axes (CANSimple, `odrive` class) and `arm_boards`, apart from the shared message.
- `rover_ekf` and the pose estimate of `docs/porting/autonomy.md`.
- `rover_health`, the chassis IMU, a full IMU frame from the wheel boards.
- AS5600 nonlinearity correction (the test rig's harmonics fit).
- A change to the `motors` command frame.
