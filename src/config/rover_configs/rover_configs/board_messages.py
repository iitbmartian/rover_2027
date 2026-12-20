"""The fields of the board messages that boards.yaml may name, by message pair.

Stm32BoardState and Stm32BoardCommand, OdriveBoardState and OdriveBoardCommand of rover_msgs (the
fields of the two pairs in docs/plans/2026-12-14-sensors-actuators-restructure.md). A frame field of
boards.yaml fills one state field (rx) or reads one command field (tx).
"""

MOTOR_STATE = (
    "current",
    "limit1",
    "limit2",
    "board_time",
    "encoder",
    "magnetic_encoder",
    "imu.gyro_rate",
)

# messages -> the state fields an rx frame field may fill
STATE = {
    "stm32": frozenset(
        [f"{motor}.{name}" for motor in ("motor1", "motor2") for name in MOTOR_STATE]
    ),
    "stm32_servo": frozenset(f"motor1.{name}" for name in MOTOR_STATE),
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
        (
            "motor1.duty",
            "motor2.duty",
        )
    ),
    "stm32_servo": frozenset(("motor1.duty", "servo")),
    "odrive": frozenset(
        (
            "requested_state",
            "control_mode",
            "input_mode",
            "input_velocity",
            "input_position",
            "velocity_feedforward",
            "pos_gain",
            "vel_gain",
            "vel_integrator_gain",
            "velocity_limit",
            "current_limit",
        )
    ),
}
# the command fields that are bools: a `send_when` names one of them
FLAGS = frozenset(("clear_errors",))
