# rover_2027

[![ci](https://github.com/iitbmartian/rover_2027/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/iitbmartian/rover_2027/actions/workflows/ci.yml?query=branch%3Amain)
![tests](https://raw.githubusercontent.com/iitbmartian/rover_2027/badges/tests.svg)
![coverage](https://raw.githubusercontent.com/iitbmartian/rover_2027/badges/coverage.svg)

[Coverage per package](https://github.com/iitbmartian/rover_2027/blob/badges/coverage.md). Test and coverage numbers appear after the first run on `main`.

ROS 2 software for the IITB Mars Rover Team: autonomy, hardware drivers, controls, simulation and the
operator interfaces. It runs on the Jetson, the Intel NUC and development laptops. The boards, buses and
computers are listed in [docs/hardware](docs/hardware/README.md).

## Setup

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and `git`.

```bash
git clone git@github.com:iitbmartian/rover_2027.git && cd rover_2027
tools/rover setup  # installs what the repo needs, asks for sudo
rover build
```

## Commands

| Command | Does |
|---|---|
| `rover build [package]` | build all, or one package and what it needs |
| `rover test [package]` | run all tests, or one package's |
| `rover check` | the style and repository checks CI runs |
| `rover create <group> <name>` | create a package with its tests |
| `rover can <action> [board ...]` | `start`, `stop`, `restart` or `status` of the CAN bus or of single boards |
| `rover sim [world]` | start the Gazebo simulator, `--headless` for no window, `--autonomy` adds the autonomy stack |

Setup puts `rover` on your path; it sources ROS itself. `rover help` lists every command, `--dry-run` shows
what one runs. On Windows use `tools\rover.cmd`. Details are in [tools](tools/README.md).

## Structure

```
src/
  interfaces/   messages, robot description, kinematics and the shared helpers (rover_msgs, rover_description,
                rover_kinematics, rover_ros_utils); planned: rover_dashboard
  autonomy/     navigation, SLAM, estimation; planned: perception
  simulation/   Gazebo, gz_ros2_control, Unity
  hardware/     sensors, CAN, actuator drivers; planned: cameras, joystick, radio link
  controls/     mobility; planned: arm, bio
  bringup/      rover_bringup, the launch files per machine
  tests/        unit, ros2 and sim tests of the groups above, shared support and the check tools
tools/          the rover command
docs/           how the code is organised, how to port, hardware, CAN, field tests, verification
deps/           third-party sources for vcstool
firmware/       microcontroller code (STM32, ESP32), not built by colcon
.claude/skills/ the team's agent skills, indexed in CLAUDE.md
```

Packages depend on the base packages in `src/interfaces` and on packages of their own group, not on other
groups. Only `src/bringup` and `src/tests` reach across groups.

## Owners and status

| State | Meaning |
|:---:|---|
| 🏆 | working on hardware |
| 🧪 | built, hardware test pending |
| 🚧 | in progress |
| 📋 | not started |

| Area | Package | Owner | State | Notes |
|---|---|---|:---:|---|
| Autonomy | `rover_ekf` | Nishant Miglani | 🧪 | GPS untested |
| Autonomy | `rover_nav2` | Ram Singhal | 🧪 | real rover settings untested |
| Autonomy | `rover_slam` | Sohan Kalidas Chelekar | 🧪 | |
| Autonomy | `rover_perception` | Ram Singhal | 📋 | |
| Hardware | `rover_can` | Ram Singhal, Ritvik Nainawatee | 🧪 | real boards pending |
| Hardware | `rover_actuators` | Ram Singhal | 🧪 | |
| Hardware | `rover_sensors` | Ram Singhal | 🚧 | more sensors to come |
| Hardware | `cameras`, `rover_joy`, `rover_comms` | Ram Singhal | 📋 | |
| Controls | `rover_mobility` | Apratim Anand, Aarav Barnwal | 🧪 | |
| Controls | `arm`, `bio` | Ram Singhal | 📋 | |
| Simulation | `rover_gazebo`, `gz_ros2_control` | Pradyun (`rover_gazebo`), Ram Singhal | 🏆 | |
| Simulation | `rover_unity` | Apratim Anand | 🚧 | board behaviour to be confirmed |
| Interfaces | `rover_msgs`, `rover_description`, `rover_kinematics`, `rover_ros_utils` | Ram Singhal | 🏆 | |
| Interfaces | `rover_dashboard` | Ram Singhal | 📋 | |
| Bringup | `rover_bringup` | Ram Singhal | 🧪 | |
| Firmware | `firmware/stm32`, `firmware/esp32` | Saikiran Guruprasad | 📋 | code to be added |
| Everything else | repository files, tools, Docker, docs | Ram Singhal | 🏆 | |

[`.github/CODEOWNERS`](.github/CODEOWNERS) sets who reviews each change. Update this table when an owner or a
state changes. Planned packages are folders with a short README and a `COLCON_IGNORE`.

## More

- [CONTRIBUTING.md](CONTRIBUTING.md): how to make a change
- [CLAUDE.md](CLAUDE.md): which skill to use for which task
- [docs/structure](docs/structure/README.md): where code goes
- [docs/porting](docs/porting/README.md): bringing in existing code
- [docs/can](docs/can/README.md): the CAN architecture
- [docs/hardware](docs/hardware/README.md): computers, boards and buses
- [docs/field](docs/field/README.md): hardware test records
- [docs/verification](docs/verification/README.md): how a change is checked
- [docs/ci](docs/ci/README.md): the CI job graph, what a change runs, and how to read a failure
