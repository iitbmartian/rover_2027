# The rover tools

One command, `rover`, sets up, builds, tests and runs the rover. This folder holds it, the two screens that show the
rover, and the scripts that run on the Pi.

| I want to | Go to |
|---|---|
| install, build and test | [First time](#first-time), [Everyday commands](#everyday-commands) |
| reach the Pi, copy code or bags | [connect](connect/README.md) |
| start and stop parts of the rover | [stack](stack/README.md) |
| watch and drive from a terminal | [panel](panel/README.md) |
| watch and drive from the browser | [rover_dashboard](rover_dashboard/README.md) |
| change values while it runs | [params](params/README.md) |
| run the rover by hand on the Pi, flash, test one board | [pi](pi/README.md) |
| add a `rover` command | [commands](commands/README.md) |

<p align="center"><img src="diagrams/overview.svg" alt="On the laptop you use the rover command, the panel or the dashboard. They start and stop programs on the Pi over SSH, and read and command the nodes over ROS domain 10. The processes on the Pi talk to the boards over CAN."></p>

The three front ends run on your laptop. They start and stop programs on the Pi over SSH, and read and command the running
nodes over ROS.

## First time

```bash
tools/rover setup            # installs what the repository needs; asks for sudo
source ~/.bashrc             # ~/.zshrc in zsh: puts rover on the PATH of this terminal
rover build
```

From then on `rover <command>` works from any folder and acts on the checkout you stand in. ROS is sourced for you, and new
terminals start ready.

For tab completion add `eval "$(rover completion)"` to `~/.bashrc`.

**On Windows** use `tools\rover.cmd` in place of `rover`. It needs Docker and `py -3 -m pip install pyyaml`. Run
`tools\rover.cmd setup` once to build its container. The container works on a copy of the checkout: the simulator report
and `bags/` come back, other files stay inside. It has no window, so start the simulator with `--headless`, and stop long
commands with Ctrl+C. `create` and `help` run on Windows itself.

## Everyday commands

```bash
# write code
rover build rover_can_bus              # one package and what it needs
rover test rover_can_bus               # its tests
rover check                            # style and repository rules, as CI runs them
rover create hardware rover_lights     # a new package with its tests

# simulate
rover sim marsyard.sdf                 # Gazebo with the wheel joints; the controls are launches of their own

# the real rover, from the laptop
rover connect --setup pi               # once per laptop
rover sync                             # one version of the code on every computer
rover up <user>@<pi-address>           # the dashboard
rover panel                            # or the terminal panel
rover bench fl 0.2 0 2                 # on the Pi: one board by hand, wheels lifted
rover can doctor                       # on the Pi: PASS, WARN or FAIL for every bus and board, with the fix
```

`rover --dry-run <command>` prints what would run and runs nothing. `rover help <command>` explains one command.

## All commands

<!-- commands -->

### Workspace

| Command | Does |
|---|---|
| `setup [--ci] [--panel]` | install what the repository needs (asks for sudo) |
| `build [package ...]` | build all, or the packages and what they need |
| `create <group> <name> [--type <type>]` | create a package with its tests |

### Quality

| Command | Does |
|---|---|
| `check [--rules]` | style hooks and repository rules; --rules for the rules alone |
| `test [package ...]` | all tests, or the tests of the named packages |
| `test lint\|unit\|ros2\|sim\|coverage [package ...]` | one stage |
| `test --layer <layer> [package ...]` | the Python tests of one layer |
| `test sim --report` | simulator tests and a report for the pull request |

### Robot

| Command | Does |
|---|---|
| `sim [world] [--headless]` | start the simulator |
| `connect [computer] [--setup] [--wait <seconds>]` | open the shell of a rover computer, or list which ones answer |
| `run <computer> -- <command ...>` | run one command on a rover computer, in its folder of the repository |
| `copy <from> <to>` | copy files to or from a rover computer: pi:<path> is a path there |
| `sync [-n] [--all] [--no-build] [--yes] [--force] [--first send\|take] \| sync <computer> --direct` | bring this checkout and the rover computers to one version, and build |
| `reboot <computer> [--force]` | start a rover computer again; it asks first |
| `shutdown <computer> [--force]` | turn a rover computer off; it asks first |
| `can start\|stop\|restart\|status [board ...] [--bus <bus>]` | every CAN bus, one bus or single boards |
| `can doctor` | checklist of the CAN system: PASS, WARN or FAIL, each with a fix |
| `stack start\|stop\|status\|watch\|record\|unrecord\|log\|joy [name]` | the whole rover stack, its recording, or the joystick of another computer |
| `bench <board> <motor1> [<motor2>] <seconds> [--servo <p>]` | run one board by hand, no limit on duty or time; Ctrl+C stops it |
| `bench <board> --velocity <v> <seconds>` | run an ODrive axis, in turn/s |
| `bench stop` | stop every board the bench runs |
| `calibrate sensors\|filter [--wheel fl\|fr\|bl\|br]` | measure the sensors of a wheel, or tune its steering filter, in a window |
| `panel [--sim gazebo\|unity] [--computer <name>] [--demo]` | the rover in one terminal screen: processes, wheels, battery, brake, driving |
| `up [user@pi] [--setup] [--sim [gazebo\|unity]]` | the whole rover from the laptop: dashboard, the Pi's stack and joystick |
| `up <process ...> [on:<computer>] [name=value] [--plan] [--sim gazebo\|unity\|mock] [--here]` | start processes, only where nodes are missing, on their computers |
| `down [process ...] [--alone] [--sim gazebo\|unity\|mock] [--here]` | stop processes; the processes above keep running and report it |
| `restart <process ...> [--sim gazebo\|unity\|mock] [--here]` | stop and start processes again |
| `status [-v] [--watch] [--sim gazebo\|unity\|mock]` | the processes of the rover and their state; -v lists the nodes |
| `logs <process> [-f]` | the log of a process, on the computer that runs it |
| `params watch\|apply\|diff\|save [--target real\|gazebo\|unity\|mock]` | YAML values on the running nodes: at every save or once, compared, or written back |

### ROS 2

| Command | Does |
|---|---|
| `ros2 <anything>` | any ros2 command, with ROS and the workspace sourced |
| `topics` | ros2 topic list -t |
| `nodes` | ros2 node list |
| `graph` | ros2 run rqt_graph rqt_graph |
| `launch <name> [argument:=value ...]` | a launch file by its short name |
| `bag record [topic ...]` | record into bags/, every topic when none is named |
| `bag play <bag> [options]` | play a bag |

### Help

| Command | Does |
|---|---|
| `help [command]` | every command, or the arguments of one; `rover` alone lists them too |
| `completion` | bash tab completion; add `eval "$(rover completion)"` to ~/.bashrc |
<!-- /commands -->

Words after `--` go to colcon, or for `sim` to the launch file. `test lint <package>` runs the hooks on that package and the
repository rules on everything.

## CAN commands

`rover can` acts on every bus of [buses.yaml](../configs/can/buses.yaml), one after the other. With a board name it asks
only the bus of that board. When a bus fails, it is named, the others are still reached, and the exit code is not zero.

```bash
rover can status                       # every bus and board
rover can stop fr fl                   # two boards
rover can restart --bus can1           # one bus
rover can doctor                       # the checklist; more in docs/can/debugging.md
```

How to read the answers: [CAN debugging](../docs/can/debugging.md).

## Debugging

| You see | Do |
|---|---|
| `rover: command not found` | `source ~/.bashrc` (`~/.zshrc` in zsh), or `tools/rover setup` again |
| a command uses the wrong checkout | it uses the one you stand in: `cd` there |
| plain text without colour | `rover setup` installs `python3-rich`; a pipe and CI are always plain |
| a missing key of `config.yaml` | the message names it; [config.yaml](config.yaml) explains each one |
| a topic of the Pi is missing | `echo $ROS_DOMAIN_ID` must be 10 on both computers |

## Where things are

| Folder or file | Holds | Runs on |
|---|---|---|
| `rover`, `rover.cmd` | the launcher for Linux and for Windows | any |
| [`config.yaml`](config.yaml) | packages, paths, launch names, shortcuts and ports of the tools | any |
| [`commands/`](commands/README.md), `app/`, `shell/` | the command line, its help and output, running programs | any |
| [`connect/`](connect/README.md) | addresses, SSH entries, keys | laptop |
| [`stack/`](stack/README.md) | the processes and the computers they run on | laptop and Pi |
| [`panel/`](panel/README.md) | the terminal panel | laptop |
| [`rover_dashboard/`](rover_dashboard/README.md) | the web page | laptop |
| [`params/`](params/README.md) | live parameters | laptop |
| [`pi/`](pi/README.md) | scripts of the Pi, and the server of the dashboard (`rover_up.py`, `up/`) | Pi and laptop |

## Tests

```bash
source install/setup.bash
python3 -m pytest src/tests/tools/tests
```

Each page above names the tests of its folder.
