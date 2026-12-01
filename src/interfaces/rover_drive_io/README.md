# rover_drive_io

What the drive stack's adapters and nodes share, so every target behaves the same.

| Module | Holds |
|---|---|
| `adapter` | `AdapterNode`: effort in with a watchdog, joint mapping, feedback out |
| `topics`, `feedback` | topic names, the wheel feedback message and its JointState mirror |
| `estop` | listening to `mobility/estop`, including one sent before the node started |
| `motor` | DC motor model and a joint with inertia and friction |
| `params`, `ages` | grouped parameters, input age and freshness |

An input that is not finite never becomes a command, and a time in the future is not fresh.
