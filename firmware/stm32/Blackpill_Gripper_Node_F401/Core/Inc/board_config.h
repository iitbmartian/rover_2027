#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#define BOARD_NAME "gripper"
/* from `ros2 run rover_configs config_hashes`; configs/can/boards.yaml holds what it covers */
#define CONFIG_HASH (0x6183)
#define PROTOCOL_VERSION (3)
#define NODE_ID (10)
#define ID_SHIFT (5)
#define BITRATE (500000)        /* CAN bit/s: 500000, 250000, 150000 (really 148148) or 125000. Same on every board and the Pi */
#define COMMAND_TIMEOUT_MS (200)
#define BOARD_PERIOD_MS (10)
#define RESTARTED_HOLD_MS (1000)
#define MOTORS_RAW_MAX (1000)

/* same frames as the wheel nodes */
#define MOTOR1_SENSORS_TYPE (12)
#define MOTOR1_SENSORS_LENGTH (8)
#define MOTOR2_SENSORS_TYPE (13)
#define MOTOR2_SENSORS_LENGTH (8)
#define MOTORS_TYPE (9)
#define MOTORS_LENGTH (6)               /* byte 5 = servo position */
#define HEARTBEAT_TYPE (2)
#define HEARTBEAT_LENGTH (2)
#define HEARTBEAT_REPLY_TYPE (6)
#define HEARTBEAT_REPLY_LENGTH (8)
#define SENSOR_CHECK_TYPE (3)
#define SENSOR_CHECK_LENGTH (4)

/* sent when a value is not available, ROS reads these as NaN */
#define MAGNET_INVALID (0xFFFF)
#define RATE_INVALID (-32768)

#define STATE_BIT_RESTARTED (0)
#define STATE_BIT_LIMIT1 (1)
#define STATE_BIT_LIMIT2 (2)
#define STATE_BIT_MAGNET_LOST (4)       /* always 0 here: this board has no magnet */
#define STATE_BIT_MOTORS_TIMED_OUT (5)

#define CHIP_STM32F401CCU 1
#define CRYSTAL_HZ (8000000)

#endif
