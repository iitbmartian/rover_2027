"""Topic and service names of the drive stack. Names are relative, remap to move them."""

CMD_VEL = "cmd_vel"  # what the drive follows, from twist_mux alone
CMD_VEL_TELEOP = "cmd_vel_teleop"  # the operator's input of twist_mux
CMD_VEL_NAV = "cmd_vel_nav"  # navigation's input of twist_mux
STEER_MODE = "mobility/steer_mode"
STEER_AIM = "mobility/steer_aim"
SETPOINTS = "mobility/wheel_setpoints"
JOINT_STATES = "mobility/joint_states"  # the plain mirror of WHEEL_FEEDBACK
WHEEL_FEEDBACK = "mobility/wheel_feedback"
EFFORT_CMD = "mobility/effort_cmd"
ESTOP = "safety/estop"
ESTOP_REQUEST = "safety/estop_request"  # std_msgs/Bool, true stops and false releases
ARM_SRV = "mobility/arm"
WHEEL_ODOM = "mobility/wheel_odom"
DIAGNOSTICS = "mobility/diagnostics"
SUSPENSION_STATES = "mobility/suspension_states"  # model joint names, from a simulator
