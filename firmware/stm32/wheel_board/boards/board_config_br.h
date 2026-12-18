/* Board br of the wheel_board project, protocol 3: raw sensor frames, no filter on the board.
 *
 * board "flashed with another configuration" and does not command it.
 */
#ifndef FIRMWARE__STM32__WHEEL_BOARD__BOARDS__BOARD_CONFIG_BR_H_
#define FIRMWARE__STM32__WHEEL_BOARD__BOARDS__BOARD_CONFIG_BR_H_

#define BOARD_PLACEHOLDER 1     /* not in the generated header */
#define MAGNET_LOST_MS (200)    /* no AS5600 reading for this long: magnet_lost */

#define BOARD_NAME "br"
#define CONFIG_HASH (0x091b)
#define PROTOCOL_VERSION (3)
#define NODE_ID (3)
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
#define STEER_END_TYPE (10)
#define STEER_END_LENGTH (4)
#define STEER_END_END_ZERO_OFFSET (0)
#define STEER_END_END_ZERO_SCALE (1)
#define STEER_END_END_INVERT_OFFSET (2)
#define STEER_END_END_INVERT_SCALE (1)
#define STEER_END_END_LIMIT_OFFSET (3)
#define STEER_END_END_LIMIT_SCALE (1)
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
#define INVERT_STEER_SENSOR 0
/* AS5600 counts (0..4095) read with the wheel straight (-0.777728 rad = 3589 counts).
 * Only the steering end limit of the board uses it: the frames carry the raw angle, and ROS takes
 * its own zero from configs/mobility/calibration.yaml. */
#define STEER_ZERO_COUNTS (3589)
/* The steering filter runs in ROS (rover_drive_control estimation/); its noise is a parameter. */

#define DRIVE_CURRENT_OFFSET (0.0f)     /* raw ADC counts */
#define DRIVE_CURRENT_SCALE (0.0f)      /* A per count; 0 here = not calibrated, sent as invalid */
#define STEER_CURRENT_OFFSET (0.0f)
#define STEER_CURRENT_SCALE (0.0f)
#define LIMIT_SWAP 0
#define LIMIT_NORMALLY_CLOSED 0

#endif  // FIRMWARE__STM32__WHEEL_BOARD__BOARDS__BOARD_CONFIG_BR_H_
