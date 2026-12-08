# rover_drive_adapter

What the drive adapters of every target (real, Gazebo, Unity, fake) share, so they behave the same.

| To change | Look in |
|---|---|
| the joint names and their order | `joints/` |
| the effort watchdog, deadband and duty hysteresis | `command/` |
| the joint mapping, source timeout and feedback publishing | `feedback/` |
| how wheel feedback and `JointState` are built and read | `messages/` |
| the motor and joint friction model and their parameters | `motor/` |
| a simulator adapter with both halves in one node | `rover_drive_adapter/adapter_node.py` |

## Run

```bash
rover build rover_drive_adapter
```
