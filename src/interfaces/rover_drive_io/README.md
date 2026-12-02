# rover_drive_io

What the drive stack's adapters and nodes share, so every target behaves the same.

| Module | Holds |
|---|---|
| `adapter` | `AdapterNode`: effort in with a watchdog, joint mapping, feedback out |
| `motor` | DC motor model and a joint with inertia and friction |

Topics, feedback, e-stop, ages and params live in `rover_ros_utils`.

An input that is not finite never becomes a command, and a time in the future is not fresh.
