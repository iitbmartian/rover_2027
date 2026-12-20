# rover command

`tools/` is the command line of this repository: setup, build, test, run and look at the rover.

Running the real rover from the Raspberry Pi: [pi/README.md](pi/README.md).

## First time

```bash
tools/rover setup
```

Setup links the command into `~/.local/bin`. From then on `rover <command>` works from any folder and acts on the
checkout you stand in. ROS is sourced for you. A link made before the launcher moved into `tools/` is renewed by
running `tools/rover setup` again.

Setup and build each add one line to your shell's startup file: `~/.zshrc` for zsh, `~/.bashrc` for any other
shell. Setup puts `~/.local/bin` on the `PATH`, and a build sources this checkout's `install/setup.bash` (or `.zsh`).
Each line goes in once, and new terminals then start ready. The first time, run the line the command prints in the
terminal you are in. CI runs (`CI` set) and `--dry-run` leave the file as it is.

For tab completion of commands, stages, options, launch names and packages, add this line to `~/.bashrc`:

```bash
eval "$(rover completion)"
```

On Windows, `tools\rover.cmd` runs the command in the ROS 2 container
([in_jazzy.py](../src/tests/tools/local/in_jazzy.py)). It needs Docker and `py -3 -m pip install pyyaml`.
Run `tools\rover.cmd setup` once to build the image. The container works on a copy of the checkout. The simulator
report and the recordings in `bags/` that a command writes come back to the checkout, other files stay in the
container. `create` and `help` run on Windows itself. The container has no terminal or window: stop long commands
with Ctrl+C, and start the simulator with `--headless`.

## Everyday use

| Command | Does |
|---|---|
| `rover build [package]` | build everything, or one package and what it needs; new shells then source the checkout |
| `rover test [package]` | all tests, or one package's |
| `rover test lint`, `unit`, `ros2` | one CI stage |
| `rover test sim --report` | simulator tests, with a report for your pull request |
| `rover check` | style and repository rules |
| `rover create <group> <name>` | new package with its tests |
| `rover sim [world] [--headless]` | start the Gazebo simulator and its joints; `--headless` for no window. The brake, the controls and the autonomy parts are launches of their own, see [rover_bringup](../src/bringup/rover_bringup/README.md#gazebo) |
| `rover can start`, `stop`, `restart`, `status [board ...]` | every CAN bus or single boards |
| `rover can doctor` | checklist of the CAN system, a fix for every WARN and FAIL |
| `rover topics`, `nodes`, `graph` | look at the running system |
| `rover launch <name>` | start a launch file by its short name |
| `rover bag record`, `play` | record or replay |
| `rover ros2 <anything>` | any ros2 command, with ROS already set up |
| `rover help [command]` | the full list |

```bash
rover build rover_can_bus                  # one package
rover test rover_can_bus                   # its tests
rover create hardware rover_lights     # a new package
rover can stop                         # every bus
rover can status --bus can1            # one bus
rover --dry-run can stop fr fl         # prints: ros2 run rover_can_bus can_control stop fr fl --service can/can0/control
```

`rover calibrate sensors` and `rover calibrate filter` open the wheel calibration windows. The wheels move: read the
[steps](../src/hardware/joints/rover_joints/README.md#calibrate-a-wheel) first.

## All commands and options

<!-- commands -->

### Workspace

| Command | Does |
|---|---|
| `setup [--ci]` | install what the repository needs (asks for sudo) |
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
| `can start\|stop\|restart\|status [board ...] [--bus <bus>]` | every CAN bus, one bus or single boards |
| `can doctor` | checklist of the CAN system: PASS, WARN or FAIL, each with a fix |
| `stack start\|stop\|status\|watch\|record\|unrecord\|log\|joy [name]` | the whole rover stack, its recording, or the joystick of another computer |
| `bench <board> <motor1> [<motor2>] <seconds> [--servo <p>]` | run one board by hand, no limit on duty or time; Ctrl+C stops it |
| `bench <board> --velocity <v> <seconds>` | run an ODrive axis, in turn/s |
| `bench stop` | stop every board the bench runs |
| `calibrate sensors\|filter [--wheel fl\|fr\|bl\|br]` | measure the sensors of a wheel, or tune its steering filter, in a window |
| `panel [--sim gazebo\|unity] [--computer <name>] [--demo]` | the rover in one terminal screen: processes, wheels, battery, brake, driving |
| `up [user@pi] [--setup] [--sim [gazebo\|unity]]` | the whole rover from the laptop: dashboard, the Pi's stack and joystick |
| `up <process ...> [name=value] [--sim gazebo\|unity] [--here]` | start processes, only where nodes are missing, on their computers |
| `down [process ...] [--sim gazebo\|unity] [--here]` | stop processes; the processes above keep running and report it |
| `restart <process ...> [--sim gazebo\|unity] [--here]` | stop and start processes again |
| `status [-v] [--watch] [--sim gazebo\|unity]` | the processes of the rover and their state; -v lists the nodes |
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

`--dry-run` before the command prints what would run. Words after `--` go to colcon, or for `sim` to the launch
file. `test lint <package>` runs the hooks on that package, and the repository rules on everything.

On a terminal `rover` alone opens the panel (`rover panel`): one full-screen view of the rover with the brake, battery,
CAN buses and processes always at the top, tabs F1, F2 and F4 to F6, and the keys of each screen in the footer. F1 Overview shows the
processes (Enter starts or stops one), the four wheels with their graphs, the command and the battery; F full set,
B bench set and Ctrl+X stop all (on every screen) ask first, W A S D drive while a key repeats and the rover stops 0.3 s after the last
repeat, 1-4 choose the steering mode, + and - the speed scale, J keys or joystick. X is the brake and R the recording on every screen,
T the next colours, ? the help and Q leaves the panel; capital and small letters do the same: quitting stops nothing on the rover. The panel needs Textual:
`rover setup` makes `~/.rover/venv` (with the system packages, for ROS) and installs the versions pinned under
`panel` in [config.yaml](config.yaml). Without it `rover panel` says so and names the fix. `rover panel --demo` shows
moving sample data without a rover. The output and `rover help` use `rich` (`python3-rich`, installed by
`rover setup`) for panels and colour; in a pipe, in CI or without `rich` they print plain text.

| Screen | Shows | Keys |
|---|---|---|
| F1 Overview | processes, wheels, command, battery, events | W A S D drive, 1-4 mode, + - scale, J joystick |
| F2 Run | each process with its nodes, and its live log | U up, D down, E restart, L follow, / filter |
| F4 Hardware | CAN buses, boards, the verdicts of `rover_health`, battery, power box, computers | G start, K stop, E restart a board, D `rover can doctor`, H health |
| F5 Params | every value: edited, on the rover, in the file | Enter edit, Ctrl+A apply, Ctrl+S save, Ctrl+E apply and restart, Ctrl+Z revert |
| F6 Topics | every topic with its true rate; images are only read while selected | / filter, Enter shows the messages |

The heart in the top bar is the verdict of the health nodes: green, yellow, red, or grey when none is heard. It is only
shown: nothing in the panel acts on it, and only X engages the brake.

## Check that it works

```bash
rover help                       # every command
rover --dry-run build            # prints what would run, changes nothing
rover launch                     # answers with the launch names: sim, mobility, hardware, teleop, arm, can
rover status                     # the processes of the rover and their state
rover can doctor                 # PASS, WARN or FAIL per check of the CAN system
rover topics                     # ros2 topic list -t
```

## Troubleshooting

| Symptom | Cause | What to do |
|---|---|---|
| `rover: command not found` | `~/.local/bin` is not on the `PATH` of this terminal | `source ~/.bashrc`, or run `tools/rover setup` again |
| `build first: rover build` | `rover sim` needs an installed workspace | `rover build` |
| `install ROS 2 <distro> first: ...` | ROS 2 is not installed on this computer | install it, or on Windows use `tools\rover.cmd` |
| `unknown package: <name>` | no such package in the workspace | `colcon list --names-only` |
| `unknown board: <b> (known: ...)` or `unknown bus: ...` | the name is not in `configs/can` | use one the message lists |
| `rover can` names a bus and exits non-zero | that bus has no manager running, the others were reached | `rover can status`, then `rover can start` |
| `rover bench: ...` | a word the Bench cannot send, or no bench node | see [rover_bench](../src/hardware/rover_bench/README.md#troubleshooting) |
| `usage: rover launch <name>, names: ...` | an unknown launch name | use one of the names listed; add one in `config.yaml` under `launch` |
| `rover panel` says Textual is missing | `~/.rover/venv` was not made | `rover setup` |
| `PyYAML is missing` | the system or Windows Python has no PyYAML | `sudo apt-get install python3-yaml`, or `py -3 -m pip install pyyaml` |
| a Windows command does nothing useful | the container has no terminal or window | stop with Ctrl+C, and start the simulator with `--headless` |

## CAN buses

`rover can` acts on every bus of [buses.yaml](../configs/can/buses.yaml), one after the other. A bus that fails or
has no manager running is named, the others are still reached, and the exit code is not zero. A board name goes to
the manager of its bus, from [boards.yaml](../configs/can/boards.yaml). `rover can status` with no board and no bus asks
`can_supervisor` first, which answers for every bus at once, and falls back to the managers when it is not running.
`rover can doctor` reads `can/status` once, runs the machine checks itself when no supervisor answers, and prints one
PASS, WARN or FAIL line with a fix each; the exit code is not zero on a FAIL ([debugging](../docs/can/debugging.md)).

## Settings

[config.yaml](config.yaml) holds the ROS distribution, apt packages, paths, rules, package defaults, launch names,
shortcuts and bag options. A missing key stops the command with its name.

## Where things are

| For | Open |
|---|---|
| reading the command line | `app/main.py` |
| the list of commands and the help | `app/command_index.py` |
| how config.yaml is read | `app/settings.py` |
| running programs, sourcing ROS, the container | `shell/` |
| a command | `commands/<workspace\|create\|quality\|robot\|ros2>/` |
| the files of a new package | `commands/create/templates/` |

A new command is a subclass of `Command` ([base.py](commands/base.py)) with its group and description, one entry
in `COMMANDS` of `command_index.py`, and its row in the table above. A new shortcut or launch name is one line of
`config.yaml` and its row.

## Test

```bash
python3 -m pytest src/tests/tools/tests/test_cli_*.py
```
