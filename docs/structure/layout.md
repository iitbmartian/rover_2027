# Layout

## Which group

| Group | Holds | Test |
|---|---|---|
| `interfaces` | messages, frame names, code every group may use, `rover_dashboard` | would two groups need it? |
| `hardware` | drivers that talk to a device: CAN, cameras, sensors, joystick, radio, actuators | does it open a port, socket or device file? |
| `controls` | turns a wanted motion into actuator commands: mobility, arm, bio | does it close a loop on an actuator? |
| `autonomy` | estimation, mapping, planning, perception | would it still make sense on another robot's drivers? |
| `simulation` | robot model, worlds, simulator bridges and plugins | is it useless without the simulator? |
| `bringup` | launch files and per-machine settings that connect groups | does it start things from two groups? |
| `tests` | all tests and test tools | |

A group depends on `interfaces` and itself, never on another group (`dep_lint.py`). Groups talk over topics,
services and actions defined by `rover_msgs` or standard messages.

When two groups need the same code or data (kinematics, wheel geometry, CAN ids, QoS profiles), it moves to a
package in `interfaces`. Do not copy it, and do not add a line to `dep_lint_allow.yaml` to reach across.

## One package or several

A package is one thing that is built, tested and owned together. Split when the parts have different
dependencies (one needs a vendor SDK), run on different machines, or change for different reasons. Do not split
by node count, and do not create a package for code with one user.

Names are lowercase with underscores. Rover packages start with `rover_` unless the group name already says it
(`controls/arm`).

## Files in a package

Create a package with `./rover new`. The licence and maintainer it writes come from the constants at the top of
`.claude/tools/new_package.py`. A C++ suite gets a `COLCON_IGNORE`. Add a folder only when it has something in it.

```
<package>/
  package.xml  README.md  contract.yaml     contract only if it publishes, subscribes or serves
  <package>/              Python: logic modules, one *_node.py per node
  include/<package>/ src/ C++: headers, sources
  scripts/                entry points of an ament_cmake package, a few lines each, no logic
  launch/                 *.launch.py
  config/                 parameter and data files
  urdf/ meshes/ worlds/ rviz/   description and simulation packages
  msg/ srv/ action/       rover_msgs only
  tools/                  run by a developer, not at run time (generators)
  docs/                   only what does not fit the README
```

- Python only: `ament_python`. Python plus installed data folders or generated files: `ament_cmake` with
  `ament_python_install_package`. C++: `ament_cmake`.
- One module per subject, named for what it holds (`wheel_split.py`), not `utils.py` or `helpers.py`.
- A node file is `<what_it_does>_node.py` and its class `<WhatItDoes>Node`.
- Everything a node reads at run time is installed and found with `get_package_share_directory`, never by a
  path into the source tree.
- Large binaries go through Git LFS. Generated files are built, not committed, unless their input is not in
  the repository. Then the file says which tool wrote it.
- Tests are never inside the package, see `src/tests/rover_tests/README.md`. The one exception is below.

## Localisation

The localisation packages are together in `src/autonomy/rover_localisation`, a plain folder, see
[LOCALISATION.md](../../src/autonomy/rover_localisation/LOCALISATION.md). Their unit, node and launch tests are
in `src/tests/autonomy/<package>`. Their simulator and performance tests are in
`rover_localisation/localisation_testing/sim`, and nowhere else.
