# rover_configs

The code that reads [configs/](../../../configs/README.md): the loader, the node parameters built from it, the
consistency check, and the wheel boards' loader, parameter composer and firmware header writer. The values
themselves live in configs/ at the repository root: `can/boards.yaml` holds the frames of each class, and each
board's node id, chip, crystal and calibration, in three layers (defaults, classes, boards). That file holds board
facts only and is the one place for each board's topic names; the values of the drive stack (`wheel_boards`) and of the
arm (`arm/boards.yaml`) belong to their control packages, which read them through `ConfigFiles`.

The package reads configs/ from the checkout (the source tree), and from `share/rover_configs` once installed.
The build installs `can/`, `arm/`, `mobility/` and `safety/` from the root folder into that share folder and writes one parameter file
per node into `share/rover_configs/ros/`.

| File | Holds |
|---|---|
| `rover_configs/loader.py` | `ConfigLoader`: reads configs/; a missing value stops with its key and file |
| `rover_configs/config_files.py` | `ConfigFiles`: the path of a file of configs/ (mobility, safety), from the share or the checkout; refuses a path outside configs/ |
| `rover_configs/board_layers.py` | `BoardLayers`: merges the defaults, class and board layers of `can/boards.yaml` key by key, refuses an unknown key, fills `{board}` and `{bus}` |
| `rover_configs/class_frames.py` | `ClassFrames`: the frames of a class as the layouts the wheel firmware reads, with the table of the firmware's field names |
| `rover_configs/board_messages.py`, `board_rule_check.py` | the fields of the board messages, and the rules `ConsistencyCheck` applies to each class: fields name real message fields, no two share a byte, offsets lie inside the length, every state field has a unit |
| `rover_configs/model.py` | frozen data: `RoverConfig`, `Bus`, `Node`, `Board`, `BoardSpec`, `CanClass`, `FrameLayout` |
| `rover_configs/can_parameters.py`, `node_parameters.py` | parameters of `can_bus`, `can_manager`, the supervisor and the board nodes; every board has its board node (`fr_board`, `shoulder_board`) |
| `rover_configs/bench_parameters.py` | `BenchParameters`: parameters of the `bench` node of rover_bench, the forms of `bench/boards.yaml`, flat |
| `rover_configs/command_mux_parameters.py` | `CommandMuxParameters`: parameters of the command mux `<board>_command_mux` in front of every board node |
| `rover_configs/consistency.py` | `ConsistencyCheck` |
| `rover_configs/launch_files.py` | `LaunchFiles`: the parameter files a launch file gives each node; the temporary ones it writes are removed when the launching process ends |
| `rover_configs/write_parameters.py` | writes the parameter file of every node, run by the build; a configuration that `ConsistencyCheck` finds a problem in (an id twice, a safe frame of the wrong length) stops the build and writes nothing |
| `rover_configs/wheel_boards/board_config.py` | `WheelConfig`, `BoardConfig`, `FrameLayout`, `FieldLayout` |
| `rover_configs/wheel_boards/config_loader.py` | `ConfigLoader` of the wheel boards; a missing value stops with its key and file |
| `rover_configs/wheel_boards/parameter_composer.py` | `ParameterComposer`: node parameters for the final frames |
| `rover_configs/wheel_boards/header_writer.py` | `HeaderWriter`: the C header of one board |
| `scripts/write_board_header` | command that writes one board folder, installed as `ros2 run rover_configs write_board_header` |

The bytes of every frame, for codec writers, are in
[frame_examples.yaml](../../tests/unit/config/rover_configs/frame_examples.yaml).

<p align="center"><img src="diagrams/one_source.svg" alt="ConfigLoader reads the YAML; ParameterComposer feeds the ROS nodes; HeaderWriter writes the header and board.yaml unless a value is to be confirmed; SettingsCheck compares them"></p>

| Step | Class | Result |
|---|---|---|
| read | `ConfigLoader` | `WheelConfig` (frozen); a missing key stops with key and file |
| ROS | `ParameterComposer` | parameters of `can_bus` and `can_manager`; `config_hashes()` for the wheel board nodes |
| firmware | `HeaderWriter` | `board_config.h` and `board.yaml` in one board folder, names as `src/tests/support/boards` expects |
| check | `SettingsCheck` of the board framework | header, `board.yaml` and YAML agree |

A value written `to_be_confirmed` is still to be read from the hardware. It loads as `None`, and the header writer
refuses a board that has one. The gear ratio comes from `rover_description/config/rover_motors.yaml`, where it is a
guess.

The wheel boards run class `wheel`. The wheel board nodes (`fr_board`), `can_bus` and `can_manager` take its frames from the parameter
files of configs/; the launch of `rover_can_boards` adds each board's own `config_hash` from `ParameterComposer` to its board node (`fr_board` gets fr's), and the heartbeat check compares it with the one the board reports.

## Use

```python
from rover_configs import CanParameters, ConfigLoader

config = ConfigLoader().load()            # the installed share, or configs/ of the checkout
CanParameters(config).can_bus("can1")
```

In a launch file, after the node's own YAML:

```python
from rover_configs.wheel_boards.parameter_composer import ParameterComposer

parameters = [node_yaml, ParameterComposer.installed().for_node("can_bus")]
```

Encode or decode a frame:

```python
from rover_configs.wheel_boards.config_loader import ConfigLoader

config = ConfigLoader().load()
data = config.frame("motors").encode(drive=0.5, steer=-0.25, sequence=7)   # f4 01 06 ff 07
can_id = config.can_id("fl", "motors")                                     # 0x049
```

Generate a board folder (header and `board.yaml`):

```bash
rover build rover_configs
ros2 run rover_configs write_board_header fr build/firmware/stm32/wheel_fr
```

Find a tuned drive file:

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # share first, then configs/ of the checkout
```

## Test

```bash
rover test rover_configs
```

Suites: `src/tests/unit/config/rover_configs` (loader, config files, board nodes, node parameters, wheel boards, data folder). The repository rule
`configs_check` loads `configs/` on every `rover check`.
