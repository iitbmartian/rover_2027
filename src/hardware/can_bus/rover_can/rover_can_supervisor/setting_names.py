"""The names of the settings of can_supervisor, by kind: what configs/can/supervisor.yaml holds."""

SOURCE = "configs/can/supervisor.yaml"
NUMBERS = (
    "period",
    "status_rate",
    "manager_timeout",
    "state_timeout",
    "confirm_timeout",
    "command_timeout",
    "recover_after",
    "collect_period",
    "command_limit",
    "flat_after",
    "log_window",
    "temperature_warn",
    "rate_window",
    "rate_fraction",
    "latency_warn",
    "restart_window",
    "snapshot_window",
    "snapshot_holdoff",
    "snapshot_notice",
    "doctor_wait",
    "control_wait",
    "control_answer",
)
COUNTS = ("max_retries", "log_lines", "snapshot_frames", "snapshot_files", "frame_depth")
SWITCHES = (
    "manager_expected",
    "recover",
    "interface_check",
    "controller_check",
    "power_check",
    "kernel_log",
    "board_details",
    "recorder",
)
TEXTS = ("buses", "setup_command", "log_dir", "topics_file", "driver_file")
NAMES = ("status_topic", "control_service", "snapshot_service", "rx_topic", "tx_topic")
