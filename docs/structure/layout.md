# Layout

## Which group

| Group | Holds | Test |
|---|---|---|
| `interfaces` | messages, services, actions, frame names | is it a definition two groups read? |
| `description` | robot model: `rover_description` (URDF, meshes, geometry data) | is it the robot's shape that two groups read? |
| `common` | node code every group may use: `rover_node_kit` | would two groups need it? |
| `config` | the reader of configs/: `rover_configs` (CAN and board values for ROS and firmware) | is it code that loads the shared YAML? |
| `hardware` | drivers that talk to a device: CAN, cameras, sensors, joystick, radio, actuators | does it open a port, socket or device file? |
| `controls` | turns a wanted motion into actuator commands: mobility, arm, bio | does it close a loop on an actuator? |
| `autonomy` | estimation, mapping, planning, perception | would it still make sense on another robot's drivers? |
| `simulation` | robot model, worlds, simulator bridges and plugins | is it useless without the simulator? |
| `station` | base station applications: `rover_dashboard` | does it run beside the operator? |
| `bringup` | launch files and per-machine settings that connect groups | does it start things from two groups? |
| `tests` | all tests and test tools | |

Folders inside a group sort packages by subject, at any depth. A package's group is its first folder under
`src`:

```
src/
  interfaces/   rover_msgs
  description/  rover_description
  common/       rover_node_kit
  config/       rover_configs (reads configs/)
  controls/     mobility/ (rover_drive_control  rover_drive_calibration  rover_drive_kinematics  rover_drive_joints
                          rover_drive_adapter_kit)
                safety/ (rover_safety)  teleop/ (rover_teleop)  bio/
                arm/ (rover_arm_control  rover_arm_kinematics)
  hardware/     can/ (rover_can_bus  rover_can_boards)
                rover_bench  input/ (rover_joy)  cameras/  comms/
  autonomy/  simulation/  station/  bringup/  tests/
configs/        CAN classes, node ids and board calibration (YAML), read by rover_configs and the firmware build
```

Any group may depend on `interfaces`, `description`, `common`, `config`, `rover_drive_kinematics`, `rover_drive_joints` and `rover_drive_adapter_kit` (in
`controls/mobility`). Otherwise it depends on its own group only; `bringup` and `tests` depend on anything
(`dep_lint.py`). Groups talk over topics, services and actions defined by `rover_msgs` or standard messages.

When two groups need the same code or data (wheel geometry, CAN ids, QoS profiles), it moves to a package in
`common` or `interfaces`. Do not copy it, and do not add a line to `dep_lint_allow.yaml` to reach across.

## One package or several

A package is one thing that is built, tested and owned together. Split when the parts have different
dependencies (one needs a vendor SDK), run on different machines, or change for different reasons. Do not split
by node count, and do not create a package for code with one user.

Names are lowercase with underscores. Rover packages start with `rover_` unless the group name already says it
(`controls/arm`).

## Files in a package

Create a package with `rover create`. The licence and maintainer it writes come from `create` in
[config.yaml](../../tools/config.yaml). A C++ suite gets a `COLCON_IGNORE`. Add a folder only when it has something in it.

```
<package>/
  package.xml  README.md  contract.yaml     contract only if it publishes, subscribes or serves
  <package>/              Python: feature folders, each with its *_node.py and logic modules
  include/<package>/ src/ C++: headers and sources, in matching feature folders
  scripts/                entry points of an ament_cmake package, a few lines each, no logic
  launch/                 *.launch.py, in sub-folders past about 5 files
  config/                 parameter and data files, in sub-folders past about 5 files
  urdf/ meshes/ worlds/ rviz/   description and simulation packages
  msg/ srv/ action/       rover_msgs only
  tools/                  run by a developer, not at run time (generators)
  docs/                   only what does not fit the README
```

- Python only: `ament_python`. Python plus installed data folders or generated files: `ament_cmake` with
  `ament_python_install_package`. C++: `ament_cmake`.
- Arrange folders so that a person can find code from the tree: [folders.md](folders.md).
- One subject per module, named for what it holds (`wheel_split.py`).
- A node file is `<what_it_does>_node.py` and its class `<WhatItDoes>Node`.
- Everything a node reads at run time is installed and found with `get_package_share_directory`, never by a
  path into the source tree.
- Large binaries go through Git LFS. Generated files are built, not committed, unless their input is not in
  the repository. Then the file says which tool wrote it.
- Tests are never inside the package, see `src/tests/README.md`.
- The README guides use (usage, what all, debugging, where things are, tests) and `docs/` explains theory and
  design. They link to each other and do not repeat: [README template](../../.claude/skills/write/skills/code-docs/references/readme.md).
