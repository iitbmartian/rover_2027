"""Topic and service names of the drive stack. Names are relative, remap to move them."""

CMD_VEL = "cmd_vel"  # what the drive follows, from twist_mux alone
CMD_VEL_TELEOP = "cmd_vel_teleop"  # the operator's input of twist_mux
CMD_VEL_NAV = "cmd_vel_nav"  # navigation's input of twist_mux
STEER_MODE = "mobility/steer_mode"  # std_msgs/String, the mode in use, latched
STEER_MODES = "mobility/steer_modes"  # rover_msgs/SteerModes, the modes on offer, latched
SET_STEER_MODE_SRV = "mobility/set_steer_mode"  # rover_msgs/SetSteerMode
STEER_AIM = "mobility/steer_aim"
SETPOINTS = "mobility/wheel_setpoints"
JOINT_STATES = "mobility/joint_states"  # the drive's joints, from the adapter of the target
JOINT_HEALTH = "mobility/joint_health"  # DiagnosticArray, one row per joint, from wheel_joints
EFFORT_CMD = "mobility/effort_cmd"
BRAKE = "safety/brake"
BRAKE_SRV = "safety/brake_request"  # std_srvs/SetBool, true stops and false releases
WHEEL_ODOM = "mobility/wheel_odom"
DIAGNOSTICS = "mobility/diagnostics"
SUSPENSION_STATES = "mobility/suspension_states"  # model joint names, from a simulator
