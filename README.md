<a href="https://github.com/iitbmartian/rover_2027/blob/badges/coverage.md"><img align="right" alt="Test Coverage" src="https://raw.githubusercontent.com/iitbmartian/rover_2027/badges/coverage.svg"></a>

# Rover Agni

Rover Agni is the Mars rover built by the IIT Bombay Mars Rover Team. This repository holds its software: the
drive and steering control, the robotic arm, autonomous navigation, and the CAN interface. The simulations are built on Gazebo and Unity.

The stack is built on ROS 2 Jazzy and Ubuntu 24.04. On the rover it runs across an Intel NUC, a Jetson and a
Raspberry Pi 5.

## Setup

```bash
git clone git@github.com:iitbmartian/rover_2027.git && cd rover_2027
tools/rover setup      # installs ROS dependencies (asks for sudo), puts `rover` on your PATH
source ~/.bashrc       # the line setup prints: ~/.zshrc in zsh; new terminals skip it
rover build            # new terminals then source this checkout's install/setup.bash
```

Setup and build each add their line to `~/.bashrc`, or `~/.zshrc` for zsh, once. Add `eval "$(rover completion)"`
to `~/.bashrc` for tab completion. On Windows the command runs in Docker: see [tools](tools/README.md#first-time).

## Simulation

```bash
rover sim                          # Gazebo, flat world: the simulator and the rover's joints
rover sim marsyard.sdf             # other worlds: bars, ledge, empty_world
```

The simulator starts no brake and no controls. Start them in two more terminals, then the keyboard window opens:

```bash
ros2 launch rover_teleop teleop.launch.py params:=configs/mobility/parameters/gazebo.yaml
ros2 launch rover_bringup mobility.launch.py parameters:=gazebo
```

The EKF, SLAM and Nav2 start by hand too: [autonomy in Gazebo](src/autonomy/rover_nav2/README.md#autonomy-in-gazebo).
All the launch files, for the rover, Gazebo and Unity: [rover_bringup](src/bringup/rover_bringup/README.md#launch-files).

In the keyboard window: `W` `S` drive, `A` `D` steer, `1` to `4` steering mode, `Space` stop, `X` brake. A gamepad:
`ros2 launch rover_teleop teleop.launch.py input:=joy`. Every key and button:
[rover_teleop](src/controls/teleop/rover_teleop/README.md#controls).

## Real rover

The rover's Raspberry Pi 5 runs the CAN buses, the board nodes and the drive stack. Your laptop runs the gamepad.
The full procedure, with the board checks and the safety list, is [tools/pi](tools/pi/README.md). Read its
safety section before the first run: **the brake is not a power cut.**

```bash
rover sync                      # laptop, after `rover connect --setup nuc`: one version of the code on every computer
```

On the Pi, after every boot:

```bash
cd ~/rover_2027                # rover build put install/setup.bash in ~/.bashrc
sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh   # brings up can0, 500 kbit/s
rover stack start input=none   # CAN, boards and drive stack; the brake starts released
rover can doctor               # PASS, WARN or FAIL for every bus and board, with the fix
```

On the laptop, with `export ROS_DOMAIN_ID=10` as on the Pi:

```bash
rover stack joy                # the Logitech F310: Start releases and engages the brake
```

| Gamepad | Does |
|---|---|
| Left stick | drive and steer |
| Back | next steering mode |
| Start | brake, and release |
| Right stick, LT and RT, D-pad, X B Y A | arm joints |

### Dashboard and panel

Two screens show and run the rover from the laptop. Both need `rover build` here; the dashboard also needs Node.js 20.19 and
`ros-jazzy-foxglove-bridge`.

```bash
rover up <user>@<pi-address> --setup   # once per Pi: an SSH key, and CAN at every boot
rover up <user>@<pi-address>           # the dashboard in the browser; the address is remembered
rover panel                            # the same rover in one terminal screen
rover up --sim gazebo                  # the dashboard on the simulator
rover panel --sim gazebo               # the panel on the simulator
rover panel --demo                     # the panel with sample data, without a rover
```

To reach the Pi and start parts of the rover from the laptop without a screen
([more](tools/stack/README.md)). The Pi runs every process but the joystick:

```bash
rover connect --setup pi               # once per laptop: address, SSH entry and key
rover connect pi                       # the shell of the Pi; without a name, who answers
rover up drive                         # CAN, every board (the arm's too), wheel loops and drive, on the Pi
rover up teleop                        # the joystick, on this laptop
rover status                           # what runs, and where
rover down                             # stop everything that rover up started
```

To test one board, wheels lifted, on the Pi:

```bash
rover stack start boards               # CAN and the boards, nothing that drives
rover can doctor                       # every connected board says PASS
rover bench fl 0.2 0 2                 # fl: motor1 duty 0.2 for 2 s
rover stack stop                       # at the end
```

| Screen | Use it to |
|---|---|
| [Dashboard](tools/rover_dashboard/README.md) | start and stop the Pi's stack, drive, change parameters, see the map and cameras |
| [Panel](tools/panel/README.md) | do the same in a terminal, with every process, board and topic |

Both may be open together on one laptop. Closing them leaves the stack on the Pi running.

### Stop, record, test one board

Stop with `rover stack stop`. Record with `rover stack record <name>`; the bags stay on the Pi.
One board on the bench, without the drive stack: `rover stack start boards` and `rover bench`
([section 7](tools/pi/README.md#7-test-one-board)).

## Development

1. Branch from an up to date `main`: `git fetch && git switch -c controls-my-change origin/main`.
2. Edit, then `rover build <package>` and `rover test <package>`.
3. `rover check` runs the style and repository rules that CI runs.
4. Open a pull request. It needs one approval and green checks. [CONTRIBUTING.md](CONTRIBUTING.md) has the rules.

A new package: `rover create <group> <name>`, which also makes its test folders.

## Debugging

| Task | Command |
|---|---|
| list topics, nodes, the graph | `rover topics`, `rover nodes`, `rover graph` |
| see the drive's state | `rover ros2 topic echo /mobility/state` |
| see the CAN buses | `rover can status`, `rover can doctor` |
| stop the rover from a terminal | `rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"` |
| record, replay | `rover bag record [topic ...]`, `rover bag play <bag>` |
| see what a command would run | `rover --dry-run <command>` |

Everything else: `rover help`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `rover: command not found` | `source ~/.bashrc` (`~/.zshrc` in zsh), or run `tools/rover setup` again |
| `package 'twist_mux' not found`, or another package | `tools/rover setup` installs the missing ROS packages |
| the rover does not move | the brake is on: `Start` on the gamepad, or `X` in the keyboard window |
| laptop and Pi do not see each other's topics | the same `ROS_DOMAIN_ID` on both, and the same network |
| the panel says `heartbeat ... LOST` | no reply for over 1 s: `rover can doctor` names the board and the fix |
| a run of `rover bench` is refused | the answer says why ([rover_bench](src/hardware/rover_bench/README.md#troubleshooting)) |
| `can0` is down or `ERROR-PASSIVE` | run `setup_can.sh` again; `ERROR-PASSIVE` means no board answers: check power and wiring |
| `rover can doctor` says a board is not ready | its firmware `CONFIG_HASH` differs from `configs/`: reflash it ([tools/pi](tools/pi/README.md#3-flash-the-boards)) |
| a wheel steers away from its target | a wheel direction is reversed: `cmd_sign` and `read_sign` of the wheel in [wheels.yaml](configs/joints/mobility/wheels.yaml) |

## Repository layout

| Folder | Holds |
|---|---|
| `src/controls/` | drive control and kinematics, the brake, teleop, arm control |
| `src/hardware/` | `rover_can_bus`, `rover_can_boards` (the board nodes), `rover_health` (battery, power box and computer health), the joystick driver |
| `src/autonomy/` | EKF, SLAM (RTAB-Map), Nav2 |
| `src/simulation/` | Gazebo, Unity, the motor models |
| `src/bringup/` | launch files that start a whole target ([rover_bringup](src/bringup/rover_bringup/README.md)) |
| `src/interfaces/`, `src/description/`, `src/common/`, `src/config/` | messages, URDF, shared node helpers, the YAML reader |
| `src/tests/` | every test, the fakes and the CI tools |
| `configs/` | the values to tune: CAN ids, boards, limits, gains, safety |
| `firmware/` | STM32 and ESP32 board code, built outside colcon |
| `tools/` | the `rover` command, the dashboard, the terminal panel and the Pi scripts |
| `docs/` | how the code is organised, CAN, hardware, test records |

[docs/structure](docs/structure/README.md) lists every package with its launch file and README.
[docs/hardware](docs/hardware/README.md) lists the computers, boards and buses.

## Maintainers

| Area | People |
|---|---|
| Drive control, kinematics, Unity, motor models | Apratim Anand, Aarav Barnwal |
| CAN, boards, teleop, arm, bringup, tools, CI | Ram Singhal, Madhav Agrawal, Ritvik Nainawatee (CAN) |
| EKF | Nishant Miglani |
| SLAM | Sohan Kalidas Chelekar |
| Nav2 | Ram Singhal |
| Gazebo | Pradyun |
| Firmware | Saikiran Guruprasad |

[`.github/CODEOWNERS`](.github/CODEOWNERS) sets who reviews each change.
