<a href="https://github.com/iitbmartian/rover_2027/blob/badges/coverage.md"><img align="right" alt="Test Coverage" src="https://raw.githubusercontent.com/iitbmartian/rover_2027/badges/coverage.svg"></a>

# rover_2027

ROS 2 software for the IITB Mars Rover Team: autonomy, hardware drivers, controls, simulation and the
operator interfaces. It runs on the Jetson, the Intel NUC and development laptops. The boards, buses and
computers are listed in [docs/hardware](docs/hardware/README.md).

## Setup

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and `git`.

```bash
git clone git@github.com:iitbmartian/rover_2027.git && cd rover_2027
tools/rover setup      # once: installs what the repository needs (asks for sudo), puts `rover` on your PATH
rover build
rover test
```

Open a new terminal if `rover` is not found right after setup.

### On Windows

The command runs in a Docker container, so start Docker Desktop first. In PowerShell, in the repository:

```powershell
py -3 -m pip install pyyaml     # once
.\tools\rover.cmd setup         # once: builds the image, which needs several GB
.\tools\rover.cmd test unit
```

The container has no windows, so start the simulator with `--headless`.

## Commands

| Command | Does |
|---|---|
| `rover build [package]` | build everything, or one package and what it needs |
| `rover test [package]` | all tests, or one package's |
| `rover test lint`, `unit`, `ros2` | one CI stage |
| `rover test sim --report` | simulator tests, with a report for your pull request |
| `rover check` | style and repository rules |
| `rover create <group> <name>` | new package with its tests |
| `rover sim [world]` | start the Gazebo simulator; `--headless` for no window, `--autonomy` adds the autonomy stack |
| `rover can start`, `stop`, `restart`, `status [board ...]`, `doctor` | the CAN bus or single boards, and its checklist |
| `rover topics`, `nodes`, `graph` | look at the running system |
| `rover launch <name>` | start a launch file by its short name |
| `rover bag record`, `play` | record or replay |
| `rover ros2 <anything>` | any ros2 command, with ROS already set up |
| `rover help [command]` | the full list |

`--dry-run` before a command shows what it would run, for example `rover --dry-run build`. Every option is in
[tools](tools/README.md).

## Structure

```
src/
  interfaces/   messages (rover_msgs)
  description/  robot model (rover_description)
  common/       shared node helpers (rover_node_kit)
  config/       rover_configs, the reader of configs/
  autonomy/     navigation, SLAM, estimation; planned: perception
  simulation/   Gazebo, gz_ros2_control, Unity
  hardware/     can_bus/ (CAN), rover_actuators, rover_sensors, input/ (rover_joy); planned: cameras/, comms/
  controls/     mobility/ (drive control, kinematics, adapter), safety/ (e-stop), teleop/ (operator input); planned: arm, bio
  station/      planned: rover_dashboard
  bringup/      rover_bringup, the launch files per machine
  tests/        unit, ros2 and sim tests of the groups above, shared support and the check tools
configs/        the CAN and board YAML read by rover_configs
tools/          the rover command
docs/           how the code is organised, how to port, hardware, CAN, field tests, verification
deps/           third-party sources for vcstool
firmware/       microcontroller code (STM32, ESP32), not built by colcon
.claude/skills/ the team's agent skills, indexed in CLAUDE.md
```

Packages depend on `src/interfaces`, `src/description`, `src/common`, `src/config`, `rover_drive_kinematics`,
`rover_drive_joints`, `rover_drive_adapter_kit` and their own group, not on other groups. Only `src/bringup` and `src/tests` reach across groups.

## Owners and status

| State | Meaning |
|:---:|---|
| 🏆 | working on hardware |
| 🧪 | built, hardware test pending |
| 🚧 | in progress |
| 📋 | not started |

| Area | Package | Owner | State | Notes |
|---|---|---|:---:|---|
| Autonomy | `rover_ekf` | Nishant Miglani | 🧪 | |
| Autonomy | `rover_nav2` | Ram Singhal | 🧪 | |
| Autonomy | `rover_slam` | Sohan Kalidas Chelekar | 🧪 | |
| Autonomy | `rover_perception` | Ram Singhal | 📋 | |
| Hardware | `rover_can` | Ram Singhal, Ritvik Nainawatee | 🧪 | |
| Hardware | `rover_actuators` | Ram Singhal | 🧪 | |
| Hardware | `rover_sensors` | Ram Singhal | 🚧 | more sensors to come |
| Hardware | `rover_joy` | Ram Singhal | 🧪 | |
| Hardware | `cameras`, `comms` | Ram Singhal | 📋 | |
| Controls | `rover_drive_control` | Apratim Anand, Aarav Barnwal | 🧪 | |
| Controls | `rover_drive_adapter_kit`, `rover_drive_joints`, `rover_safety`, `rover_teleop` | Apratim Anand, Aarav Barnwal | 🧪 | |
| Controls | `arm`, `bio` | Ram Singhal | 📋 | |
| Simulation | `rover_gazebo`, `gz_ros2_control` | Pradyun (`rover_gazebo`), Ram Singhal | 🏆 | |
| Simulation | `rover_unity` | Apratim Anand | 🚧 | |
| Simulation | `rover_motor_model` | Apratim Anand, Aarav Barnwal | 🧪 | |
| Interfaces | `rover_msgs`, `rover_description` | Ram Singhal | 🏆 | |
| Common | `rover_node_kit` | Ram Singhal | 🏆 | |
| Config | `rover_configs` | Ram Singhal | 🧪 | |
| Tests | `rover_fakes` | Ram Singhal, Madhav Agrawal | 🧪 | |
| Controls | `rover_drive_kinematics` | Ram Singhal | 🏆 | |
| Station | `rover_dashboard` | Ram Singhal | 📋 | |
| Bringup | `rover_bringup` | Ram Singhal | 🧪 | |
| Firmware | `firmware/stm32`, `firmware/esp32` | Saikiran Guruprasad | 📋 | code to be added |
| CI | `.github/`, `src/tests/tools`, `support`, `ros2/system`, `docs/ci` | Ram Singhal, Madhav Agrawal | 🏆 | |
| Tools | `tools/`, the `rover` command | Ram Singhal, Madhav Agrawal | 🏆 | |
| Everything else | repository files, Docker, docs | Ram Singhal | 🏆 | |

[`.github/CODEOWNERS`](.github/CODEOWNERS) sets who reviews each change. Update this table when an owner or a
state changes. Planned packages are folders with a short README and a `COLCON_IGNORE`.

## More

- [CONTRIBUTING.md](CONTRIBUTING.md): how to make a change
- [CLAUDE.md](CLAUDE.md): which skill to use for which task
- [docs/structure](docs/structure/README.md): where code goes, and a table of every package with its launch file and README
- [docs/porting](docs/porting/README.md): bringing in existing code
- [docs/can](docs/can/README.md): the CAN architecture
- [docs/hardware](docs/hardware/README.md): computers, boards and buses
- [docs/field](docs/field/README.md): hardware test records
- [docs/verification](docs/verification/README.md): how a change is checked
- [docs/ci](docs/ci/README.md): the CI job graph, what a change runs, and how to read a failure
