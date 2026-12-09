# Software diagrams

Two coloured diagrams of the rover software. Each `.svg` is drawn from the `.flow.yaml` beside it.

| Diagram | Shows |
|---|---|
| ![Packages](rover_overview.svg) | [rover_overview](rover_overview.flow.yaml): every package, the hardware and simulators beyond it, and the main topics |
| ![Drive path](drive_path.svg) | [drive_path](drive_path.flow.yaml): joystick to wheel boards and back to odometry, every topic with its message type |

Colours: grey is interfaces and common, blue is controls, pink is hardware, dark blue is simulation and tests,
green is autonomy, yellow is bringup, dashed grey is a package not built yet.

Topic names and types come from `src/tests/ros2/system/interfaces.yaml` and each package's `contract.yaml`.
Labels give the message name, as in `Joy`, with the package prefix (`sensor_msgs/msg/Joy`) in the contract.

## Redraw

```bash
python3 .claude/skills/write/skills/flowchart/scripts/draw.py docs/structure/diagrams/*.flow.yaml
python3 .claude/skills/write/skills/flowchart/scripts/draw.py --check
python3 .claude/skills/write/skills/flowchart/scripts/draw.py docs/structure/diagrams/*.flow.yaml --png <folder>
```

The last command saves a picture of each SVG, to look for overlaps.
