/* Board bl of the wheel_board project, protocol 2: raw sensor frames, no filter on the board.
 *
 * Written by hand, until the values of configs/ are all confirmed and write_board_header can make it
 * (ros2 run rover_configs write_board_header bl <folder>, which refuses while a value is still to_be_confirmed).
 * Kept equal to configs/can/boards.yaml by src/tests/unit/config/rover_configs/test_wheel_board_headers.py:
 * node id, protocol version, frame types and lengths, scales, periods, state bits and CONFIG_HASH. A change
 * in configs/ that moves the hash needs this file updated and the board flashed again, or ROS reports the
 * board "flashed with another configuration" and does not command it.
 * The calibration (zero, inverts, current offsets and scales) is the one the wheel firmware had before.
 */
#ifndef WHEEL_BOARD_CONFIG_H
#define WHEEL_BOARD_CONFIG_H

#define BOARD_PLACEHOLDER 1     /* not in the generated header */
#define MAGNET_LOST_MS (200)    /* no AS5600 reading for this long: magnet_lost */

#define BOARD_NAME "bl"
#define CONFIG_HASH (0x5aa7)
#define PROTOCOL_VERSION (2)
#define NODE_ID (4)
#define ID_SHIFT (5)
#define BITRATE (500000)
#define COMMAND_TIMEOUT_MS (200)
#define BOARD_PERIOD_MS (10)
#define RESTARTED_HOLD_MS (1000)
#define REPLY_DEADLINE_MS (200)
#define WATCHDOG_TIMEOUT_MS (500)
#define MOTORS_RAW_MAX (1000)

#define MOTOR1_SENSORS_TYPE (12)
#define MOTOR1_SENSORS_LENGTH (8)
#define MOTOR2_SENSORS_TYPE (13)
#define MOTOR2_SENSORS_LENGTH (8)
#define MOTOR1_SENSORS_CURRENT_SCALE (0.1f)   /* A per count of the frame, steering */
#define MOTOR2_SENSORS_CURRENT_SCALE (0.25f)  /* A per count of the frame, drive */
#define MOTOR1_SENSORS_RATE_SCALE (0.00109083f)  /* rad/s per count, 1/16 deg/s */
#define MOTOR2_SENSORS_RATE_SCALE (0.00109083f)
#define MOTORS_TYPE (9)
#define MOTORS_LENGTH (5)
#define HEARTBEAT_TYPE (2)
#define HEARTBEAT_LENGTH (2)
#define HEARTBEAT_REPLY_TYPE (6)
#define HEARTBEAT_REPLY_LENGTH (8)

#define STATE_BIT_RESTARTED (0)
#define STATE_BIT_LIMIT_LEFT (1)
#define STATE_BIT_LIMIT_RIGHT (2)
#define STATE_BIT_STEER_CUT (3)
#define STATE_BIT_MAGNET_LOST (4)
#define STATE_BIT_MOTORS_TIMED_OUT (5)

#define CHIP_STM32F401CCU 1
#define CRYSTAL_HZ (8000000)
#define INVERT_DRIVE_MOTOR 0
#define INVERT_STEER_MOTOR 0
#define INVERT_DRIVE_ENCODER 0
#define INVERT_STEER_SENSOR 0
/* AS5600 counts (0..4095): the angle read with the wheel straight, from the calibration of this wheel
 * (-1.233321 rad = 3292 counts). The board takes it off in count space. */
#define STEER_ZERO_COUNTS (3292)
/* The steering filter runs in ROS (rover_drive_control estimation/), its noise is a ROS parameter. */
#define DRIVE_CURRENT_OFFSET (0.0f)     /* raw ADC counts */
#define DRIVE_CURRENT_SCALE (0.0f)      /* A per count; 0 here = not calibrated, sent as invalid */
#define STEER_CURRENT_OFFSET (0.0f)
#define STEER_CURRENT_SCALE (0.0f)
#define LIMIT_SWAP 0
#define LIMIT_NORMALLY_CLOSED 0

#endif
