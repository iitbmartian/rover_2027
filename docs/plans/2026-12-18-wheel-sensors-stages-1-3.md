# Wheel sensors, stages 1 to 3 (issue #164)

Status: built (stages 1 to 3), approved by Apratim Anand (requester), 2026-12-18

Approved by the requester on 2026-12-18. Branch `wheel-sensors/stages-1-3`, one branch, commit and push per stage.
Source: `issue164-source.md` (the issue body). Defaults of its open questions 1 to 12 are accepted.
Out of scope here: stages 4 to 7 (firmware, protocol 2, docs, arm boards). Nothing changes on the running rover.

Shared areas touched: `rover_msgs`, `configs`, `rover_configs`.

## Facts found before planning
- `mask` already exists in `FieldLayout` (`model.py`), `can_parameters.py`, `consistency.py`, `codec.cpp`, and the
  supervisor `board_parameters.cpp`; there is no shift, and `board_layers.py` `FIELD` has no `mask` key.
- Supervisor `board_layout.cpp` compares `invalid` before the mask; the target order is after the mask, everywhere.

## Stage 1: bit fields
mask key and shift (decode shifts down by the lowest set bit, encode ORs in), shared byte when masks do not
overlap, `invalid` after the mask, `range` on any count field. Files: `board_layers.py`, `class_frames.py`,
`model.py`, `board_node_parameters.py`, `board_rule_check.py`, `consistency.py`, `codec.cpp/.hpp`, `board_parameters.cpp`,
`frame_decoder_logic.cpp`, `frame_encoder_logic.cpp`, supervisor `board_layout.cpp`.
Done when: existing snapshots unchanged; examples A to D of the issue decode and encode in C++ and Python.

## Stage 2: motor fields
Append `board_time`, `board_time_range`, `encoder`, `encoder_range`, `magnet`, `magnet_range`, `rate` (float64, NaN
not sent) to `Stm32MotorState.msg`; `Stm32Fields`; `board_messages.py`; `BoardHeartbeat.msg` comment.
Done when: `test_fields.cpp` sets and blanks every new field.

## Stage 3: steer filter
New `rover_drive_control/estimation/`: `board_clock.py`, `count_unwrap.py`, `steer_filter.py`, `drive_counter.py`,
plain classes, frozen dataclass settings (defaults from the issue's parameter table, rad units). Not wired in.
Done when: the 8 cases of `steer_filter_host_test.c` pass against `SteerFilter`; unwrap, clock and drive tests pass.

## Tests (first)
`test_consistency.py`, `test_board_node_parameters.py`, `test_board_layers.py`, `test_frame_decoder.cpp`,
`test_frame_encoder.cpp`, `test_board_parameter_table.cpp`, `test_fields.cpp`, new `test_count_unwrap.py`,
`test_board_clock.py`, `test_steer_filter.py`, `test_drive_counter.py` (under `src/tests/unit/...`).

## Rules
Commits: gitmoji, imperative, no AI trailers (CLAUDE.md). GitHub text is approved by the person first. No PR unless asked.

## Stage 4 (approved by Apratim Anand, 2026-12-18; same branch wheel-sensors/stages-1-3)
Shared plain C in `firmware/stm32/common/` (`motor_frame`, `motor_calibration`, `command_rules`, `heartbeat_reply`),
one project `firmware/stm32/wheel_board/` from `Blackpill_Wheel_Node_FL_F401` with `-DBOARD`/`BOARD=` choosing
`boards/board_config_<w>.h`, a Makefile, `board.yaml`, the four board tests under `src/tests/ros2/firmware/wheel_board/`,
host tests under `src/tests/unit/firmware/stm32/`. Removed: steer_filter.c/.h and its host test, steer_init,
steer_poll, drive_omega_update, steer_angle_*, CAN_Send_Sensors, the limit frame send. CANSPI.c: TXB0 and TXB1 periodic
mailboxes, events through TXB2. Old wheel folders untouched. Protocol version 2: never flash before stage 5.
ARM build: not run until arm-none-eabi-gcc is installed (the person installs it).
