# Board firmware: rules and checks

What the boards must do on their side and the checks a person runs on a real board. The frames and the owners of each
part are in [boards](boards.md). Found by reading the firmware.

## What the firmware still has to change

| Boards | Change | Until then |
|---|---|---|
| wheels | the final frames of class `wheel` (`docs/plans/2026-12-08-wheel-ros.md`) | ROS reads no other wheel frames |
| wheels | the command rules F1 to F5 below (newest frame only, stale by sequence, zero at boot) | an old command can still sit in the board's receive buffer after a stall |
| wrist, link base | give one of them another node id: both use 9 (in `configs/can/boards.yaml`: wrist 9, base 8) | the base is not reached, and a base on the bus acts on the wrist's commands and answers its heartbeat |
| link base | retry a failed CAN start | a power cycle |
| link base | pull resistors on the limit switch pins, if the wiring has none | switches may read at random |
| all | check the MCP2515 crystal: the wheel code assumes 8 MHz, the other boards' bit timing 16 MHz | a wrong one gives a wrong bit rate |
| all | check the direction pins and signs on a test stand | every direction is a setting (`cmd_sign` in the `wheel_boards` block, `motors` and `axes` of `configs/arm/boards.yaml`), none verified |

## What the firmware does with commands

The software sends the newest command only: each topic and the driver keep one waiting command per board and frame
type (latest wins), and a board that comes back after a restart is sent commands given after its return. The board
completes this on its side, so that a command that waited in a buffer never moves a motor. The items are for the wheel
boards (class `wheel`); the other STM32 boards take the same rules for their `motors` frame. Each item has a check that
a person runs on a bench with the wheel off the ground.

| # | The board | Fields it relies on | Check |
|---|---|---|---|
| F1 | On every receive, drains the CAN receive FIFO of the controller and its software buffer into one pass, applies the last `motors` frame of that pass once, and handles the other frame types in arrival order | `motors.motor2.duty`, `motors.motor1.duty`, `motors.sequence` (offset 4); `heartbeat_reply.overflows` (offset 7) | Hold the main loop, send `motors` frames with drive 1 to 20 (sequence 1 to 20), release it: the motor goes to drive 20, no step through the others, and `overflows` stays 0 |
| F2 | Treats a `motors` frame as old when its `sequence` is not ahead of the last applied one (the counter runs 1 to 255 and wraps to 1; 0 is the safe frame), and drops it | `motors.sequence`, `heartbeat_reply.last_sequence` (offset 6) | Send sequence 10, then 9: the board keeps 10 and `last_sequence` reads 10. Send 255, then 1: 1 is ahead and is applied |
| F3 | Treats the command as stale after N board cycles without a new sequence, with N = `motors.timeout` / `settings.board_period` (0.2 s / 0.02 s = 10), applies the safe frame (`motors.safe`, both PWM at 0) and sets the `motors_timed_out` bit | `motors.timeout`, `settings.board_period`, `heartbeat_reply.state` bit 5 (`status.bits.motors_timed_out`) | Stop sending: both motors reach PWM 0 within 10 cycles and the bit is set. The next fresh frame clears it |
| F4 | Holds PWM 0 on both motors from reset until the first fresh `motors` frame arrives, and flushes the receive FIFO and the software buffer once the CAN controller is up, so nothing sent before the restart is read | `motors.sequence`, `heartbeat_reply.state` bits 0 (`restarted`) and 5, `heartbeat_reply.last_sequence` | Reset the board while commands stream: PWM stays 0 and `last_sequence` reads 0 until the first frame sent after the reset, whose sequence is then applied |
| F5 | Reports what it did in every `heartbeat_reply`, so the software can see a restart and the last command used | `heartbeat_reply.state` bit 0 (`restarted`, held for `settings.restarted_hold` after the first reply), `last_sequence`, `config_hash` | After a reset the replies have `restarted` set and `last_sequence` 0 until the first command, and `restarted` clears `settings.restarted_hold` after the first reply |

The ROS side of these rules is proved with the fake wheel board (`FakeWheelBoard` in `src/tests/support/rover_fakes`),
which follows F3 and F5 and restarts with its motors at zero as F4 says; it leaves F1 and F2 to the board.

## Before every rover test

Run with the wheels off the ground and the brake engaged, and release it only when a step needs motion.

1. **Every wheel board answers.** `rover can status` shows every board healthy. Turn each wheel by hand: only its
   `hw/<board>/state` values change.
2. **Every wheel is ready.** `ready` of each `hw/<board>/health` is true for all four wheels.
3. **Angles are right.** The angles in `mobility/wheel_feedback` follow the real wheels in direction and settle within
   about 0.2 s.
4. **No dropped samples.** `wheel_boards` does not warn about samples stamped far from the node clock.
5. **A lost board stops its wheel alone.** With a small command driving, unplug one wheel board: `mobility/state` keeps
   `state` 1 and its `reason` names that wheel (`fl: no feedback for 0.4 s`), that wheel's duty goes to zero and the other
   three keep theirs. Plug the board back in and the wheel runs again by itself.

Start the drive with `ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy` after checking that
the channel is `can0` and not the virtual `vcan0`.

## Steering zero

The wheel board sends the magnet count as it reads it. ROS takes the zero off with
`configs/mobility/calibration.yaml` ([Calibrate a wheel](../../src/controls/mobility/rover_drive_control/README.md#calibrate-a-wheel)).

The board stops steering past 130 degrees either side. ROS tells each board where straight ahead is, in the
`steer_end` frame (type 10), about once a second while it commands the wheel:

| Field | Bytes | Value |
|---|---|---|
| `end_zero` | 0, 1 | AS5600 count with the wheel straight; 65535: the board's own |
| `end_invert` | 2 | 1: that count goes down for a positive command |
| `end_limit` | 3 | 0: no stop; the limit switches and the ROS limit stay |

The zero is the one of a `verified` calibration, so calibrating a wheel needs no flashing. Until a frame arrives, and
while the calibration is unverified, the board uses `STEER_ZERO_COUNTS` of its header with the stop on. The parameter
`steer_end_stop` of `wheel_boards` (default true) switches the stop. A board that restarts goes back to its built in
zero until the next frame.

## Protocol 3

The `wheel_board` project sends protocol 3 ([frames](boards.md#the-motor-sensor-frame)). ROS refuses a board of the
other protocol (`ready` false, `protocol version 1`), so the four wheels and ROS are updated together. Build one image
per wheel with `make BOARD=fr` (or `fl`, `br`, `bl`) in `firmware/stm32/wheel_board`.

**Warning: new firmware can drive a motor unexpectedly.** The rover or a joint can move and cause injury or damage.
Lift the wheels off the ground, unload other actuators and keep the power stop in reach.

No wheel board has run this project yet. The current scales of the frame are placeholders for electronics to confirm.

## Known gaps

- By its code the wheel firmware stops the motors after 200 ms without a PWM command. `rover_can_bus` also zeros them
  after its `command_timeout`.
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
