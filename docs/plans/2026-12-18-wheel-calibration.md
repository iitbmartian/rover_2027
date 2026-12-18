# Wheel calibration in ROS and running one motor alone (#170, #171)

Status: built (approved by Apratim Anand)
#172 (backlash) is left out until bench measurements exist.

Decisions: zero and sensor inverts move to `configs/mobility/calibration.yaml`; motor inverts stay on the board; the
board keeps a rough zero only for its 130 degree steering cut; firmware goes to protocol 3; services on
`wheel_boards`; a run is refused when unconfirmed, braked, driven (non-zero effort), board not ready, duty above 0.2
or longer than 10 s (defaults 0.1, 2 s); an unverified wheel drives with a warning; sensors that disagree make the
steering angle unknown until recalibrated or restarted; current offset and gain are applied in ROS; `quad_zero` and
the magnet to quadrature offset are only reported, as the count restarts at power up.

Parts: `calibration/{wheel_calibration,agreement_check,calibration_fit}.py`, `bench/{independent_run,sample_recorder}.py`,
`rover_msgs/srv/{RunMotor,CalibrateWheel}.srv`, `wheel_track.py`, `wheel_boards_node.py`, firmware `wheel_board` and
`common`, `tools/commands/robot/calibrate.py`, docs and tests.
