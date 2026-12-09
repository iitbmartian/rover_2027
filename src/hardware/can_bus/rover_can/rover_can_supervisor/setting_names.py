"""The names of the settings of can_supervisor, by kind: what config/can_supervisor.yaml holds."""

SOURCE = "config/can_supervisor.yaml of rover_can"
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
)
COUNTS = ("max_retries", "log_lines", "snapshot_frames", "snapshot_files")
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
