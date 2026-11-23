# Rover software monorepo

Software for the IITB Mars Rover Team: autonomy, electronics and controls, comms, sensors,
simulation and user interfaces, in one repository.

> **Status: scaffold.** The structure, tooling and CI are in place. Packages are being ported from
> the four old repositories one at a time, see [docs/migration.md](docs/migration.md).
> Name and license are not decided yet.

## Layout

| Directory | Contents |
|---|---|
| [`src/interfaces`](src/interfaces) | `rover_msgs`, the only place messages, services and actions are defined |
| [`src/common`](src/common) | small shared libraries (CAN ids, frame names), no ROS nodes |
| [`src/electronics`](src/electronics) | CAN, mobility, arm, joystick, gripper |
| [`src/autonomy`](src/autonomy) | navigation, SLAM, EKF, strategy, perception |
| [`src/comms`](src/comms) | camera streaming, base station link |
| [`src/sensors`](src/sensors) | camera and sensor packages (planned) |
| [`src/payload`](src/payload) | biobox and science payload (planned) |
| [`src/simulation`](src/simulation) | robot description, Gazebo, Unity |
| [`src/ui`](src/ui) | user interfaces (planned) |
| [`src/bridges`](src/bridges) | glue between subsystems, for example `/cmd_vel` to drive commands |
| [`src/bringup`](src/bringup) | launch files and per-machine profiles, the only place that wires packages together |
| [`contract`](contract) | one file per package listing the topics it publishes and subscribes |
| [`deps`](deps) | third-party sources pinned for `vcs import` |
| [`docker`](docker) | CI and development images, amd64 and arm64 |
| [`docs`](docs) | MkDocs site: architecture, design guide, setup, migration |
| [`hardware`](hardware) | CAD exports and notes |
| [`tests`](tests) | cross-package integration and simulation tests |
| [`tools`](tools) | repo scripts: new package template, dependency lint, contract check |

## Quick start

Targets: Ubuntu 24.04 and ROS 2 Jazzy, on the Jetson (native), the Intel NUC and laptops.

```bash
sudo apt install git-lfs && git lfs install
git clone git@github.com:iitbmartian/rover_2027.git
cd rover_2027
vcs import src/third_party < deps/all.repos   # third-party code, pinned
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose
```

More in [docs/setup.md](docs/setup.md).

## Rules in one minute

1. Subsystem packages depend only on `rover_msgs` and `src/common`. They never depend on each other.
2. Only `src/bringup` wires packages together.
3. Add a package with `tools/new_package.py`. Adding should never mean editing someone else's files.
4. Every package ships tests. CI must be green and one owner must approve.

Details: [CONTRIBUTING.md](CONTRIBUTING.md) and [docs/design_guide.md](docs/design_guide.md).
