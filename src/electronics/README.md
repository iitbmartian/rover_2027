# electronics

Motors, CAN, arm, joystick and gripper control.

| Package | Scope |
|---|---|
| `can_controller` | CAN bus node: frames and forwards CAN messages |
| `mobility` | drive and steering controllers (waiting for the updated code) |
| `arm_control` | arm kinematics and joint control |
| `joy_teleop` | joystick to command translation |
| `gripper` | gripper over CAN |

Create a package with `python3 tools/new_package.py electronics <name>`. Placeholder directories below
contain a README and a `COLCON_IGNORE`, which `new_package.py` removes.
