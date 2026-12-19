"""The fields of the board messages that boards.yaml may name, by message pair.

Stm32BoardState and Stm32BoardCommand, OdriveAxisState and OdriveAxisCommand of rover_msgs (the
fields of the two pairs in docs/plans/2026-12-14-sensors-actuators-restructure.md). A frame field of
boards.yaml fills one state field (rx) or reads one command field (tx).
"""

MOTOR_STATE = (
    "angle",
    "velocity",
    "current",
    "limit1",
    "limit2",
    "board_time",
    "encoder",
    "magnet",
    "rate",
)
SENSORS = ("magnetic_encoder_status", "imu_status", "imu_ok", "i2c_errors")

# messages -> the state fields an rx frame field may fill
STATE = {
    "stm32": frozenset(
        [f"{motor}.{name}" for motor in ("motor1", "motor2") for name in MOTOR_STATE]
        + [f"sensors.{name}" for name in SENSORS]
    ),
    "odrive": frozenset(
        (
            "axis_error",
            "axis_state",
            "procedure_result",
            "position_estimate",
            "velocity_estimate",
        )
    ),
}
# messages -> the command fields a tx frame field may read
COMMAND = {
    "stm32": frozenset(
        ("motor1.duty", "motor2.duty", "request_check", "end_zero", "end_invert", "end_limit")
    ),
    "odrive": frozenset(
        (
            "estop",
            "requested_state",
            "control_mode",
            "input_mode",
            "input_position",
            "velocity_feedforward",
            "input_velocity",
        )
    ),
}
# the command fields that are bools: a `send_when` names one of them
FLAGS = frozenset(("request_check", "estop"))
