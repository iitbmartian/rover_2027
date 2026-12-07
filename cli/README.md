# rover command

One entry point for working on this repository: setup, build, test, run and look at the rover.

`./rover <command>` works from the repository root. `./rover setup` links it into `~/.local/bin`, and `rover`
then acts on the checkout you stand in. ROS is sourced for you.

On Windows, `rover.cmd` runs the command in the ROS 2 container
([in_jazzy.py](../src/tests/tools/local/in_jazzy.py)). It needs Docker and `py -3 -m pip install pyyaml`.
Run `rover setup` once to build the image. The container works on a copy of the checkout. The simulator report
and the recordings in `bags/` that a command writes come back to the checkout, other files stay in the
container. `rover new` runs on Windows itself. The container has no terminal or
window: stop long commands with Ctrl+C, and start the simulator with `--headless`.

## Commands

| Command | Does |
|---|---|
| `setup [--ci]` | install what the repository needs (asks for sudo); `--ci` leaves out hooks and the link |
| `build [package ...]` | build all, or the packages and what they need |
| `test [package ...]` | all tests through `colcon test`, or the tests of the named packages |
| `test lint\|unit\|ros2\|sim\|coverage [package ...]` | one stage |
| `test --layer unit\|ros\|rostest\|ros2\|sim [package ...]` | the Python tests of one layer |
| `test sim --report` | simulator tests, and `test-results/sim_report.md` to attach to a pull request |
| `check [--rules]` | style hooks and repository rules; `--rules` for the rules alone |
| `new <group> <name>` | create a package with its tests |
| `sim [world] [--headless] [--autonomy]` | start the simulator |
| `can start\|stop\|restart\|status [board ...]` | the CAN bus or single boards |
| `ros2 <anything>` | any `ros2` command |
| `topics`, `nodes`, `graph` | topic list with types, node list, `rqt_graph` |
| `launch <name> [argument:=value ...]` | `sim`, `pipeline`, `mobility` or `can` |
| `bag record [topic ...]` | record into `bags/`; every topic when none is named |
| `bag play <bag> [options]` | play a bag |

`--dry-run` before the command prints what would run. Words after `--` go to colcon, or for `sim` to the launch
file. `test lint <package>` runs the hooks on that package, and the repository rules on everything.

## Settings

[config.yaml](config.yaml) holds the ROS distribution, apt packages, paths, rules, launch names, shortcuts and
bag options. A missing key stops the command with its name.

## Where things are

| For | Open |
|---|---|
| reading the command line | `rover_cli/app.py` |
| how config.yaml is read | `rover_cli/settings.py` |
| running programs, sourcing ROS, the container | `rover_cli/shell/` |
| a command | `rover_cli/commands/<workspace\|quality\|robot\|ros2>/` |

A new command is a subclass of `Command` ([base.py](rover_cli/commands/base.py)) and one entry in `COMMANDS`
of `app.py`. A new shortcut or launch name is one line of `config.yaml`.

## Test

```bash
python3 -m pytest src/tests/tools/tests/test_cli_*.py
```
