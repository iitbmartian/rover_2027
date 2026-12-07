# Run sheet

One page that the operator can follow beside the hardware. Write each command in full, ready to copy.

## Hazards and stop

Write each hazard that applies as hazard, consequence, action.

| Hazard | Consequence | Action |
|---|---|---|
| a wheel or joint moves unexpectedly | crushed fingers, a rover driving off a stand | stand clear, wheels off the ground, hand on the power cut |
| a software stop depends on the computer, the network and the board | the output stays on when one of them hangs | cut motor power at the switch or battery connector |
| a wrong steering or position feedback sign | the joint runs into its mechanical end | one joint, smallest command, cut power as soon as it moves away from the target |
| an arm joint loses power or holds position | the arm falls, or stays rigid and loaded | support the arm and keep out from under it |
| battery, wiring or a stalled motor | heat, fire | check polarity before connecting; disconnect on smell, smoke or heat |
| a replayed bag or a second command source | motion that nobody asked for | one command source; replay on a machine with no hardware |

State at the top of the sheet:

- **Stop:** the physical action that cuts motor power, tried once before the first motion.
- **Software stop:** the command or button, and what it reaches. Read this from the code.
- **People:** who operates, who holds the stop, the word that means stop.

## Setup

- Version tested: commit, uncommitted changes, firmware version on each board.
- Hardware connected, and what is left unplugged.
- Supports, battery or supply, current limit.
- Machines, bus interface, launch command and parameter files.
- Capture started before step 1 (below).

## Steps

| # | Operator does | Expected | Stop if | Result |
|---|---|---|---|---|
| 1 | one action, with the full command | what to see, with number and unit | the sign to abort | filled from the report |

Give each step one new thing. End the sheet with the shutdown steps: command zero, stop the nodes, cut power.

## What to capture

| Capture | How |
|---|---|
| bag | [rosbag](../../../../ros2/skills/test/references/rosbag.md): commands, feedback, diagnostics, `/tf`, `/tf_static` |
| CAN log | `candump -l <interface>` in its own terminal ([SocketCAN](../../../../ros2/skills/hardware/references/socketcan.md)) |
| version | `git rev-parse --short HEAD` and `git status --short` on each machine |
| parameters | `ros2 param dump <node>` for the nodes under test |
| photos or video | direction of motion, wiring, positions used for zero |

Bags, logs and video stay outside git. The record names each file and where it is kept.
