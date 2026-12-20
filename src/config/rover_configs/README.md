# rover_configs

The code that reads [configs/](../../../configs/README.md): the loader, the node parameters built from it, the
consistency check, the config hash of each board and the launch files' parameter files. The values
themselves live in configs/ at the repository root: `can/boards.yaml` holds the frames of each class, and each
board's node id, chip, crystal and calibration, in three layers (defaults, classes, boards). That file holds board
facts only and is the one place for each board's topic names; the values of the drive stack and of the
arm (`arm/boards.yaml`) belong to their control packages, which read them through `ConfigFiles`.

The package reads configs/ from the checkout (the source tree), and from `share/rover_configs` once installed.
The build installs `can/`, `arm/`, `mobility/` and `safety/` from the root folder into that share folder and writes one parameter file
per node into `share/rover_configs/ros/`.

| File | Holds |
|---|---|
| `rover_configs/loader.py` | `ConfigLoader`: reads configs/; a missing value stops with its key and file |
| `rover_configs/config_files.py` | `ConfigFiles`: the path of a file of configs/ (mobility, safety), from the share or the checkout; refuses a path outside configs/ |
| `rover_configs/board_layers.py` | `BoardLayers`: merges the defaults, class and board layers of `can/boards.yaml` key by key, refuses an unknown key, fills `{board}` and `{bus}` |
| `rover_configs/current_sensors.py` | `CurrentSensorFile`: the zero and scale of each motor's current sensor, from `can/current_sensors.yaml` |
| `rover_configs/class_frames.py` | `ClassFrames`: the frames of a class as `FrameLayout`s; a field keeps the name of the message field it fills or reads |
| `rover_configs/config_hash.py` | `ConfigHashes`: the hash of each board that reports one, which its board node compares with the reply; `scripts/config_hashes` prints them |
| `rover_configs/board_messages.py`, `board_rule_check.py` | the fields of the board messages, and the rules `ConsistencyCheck` applies to each class: fields name real message fields, no two share a byte, offsets lie inside the length, every state field has a unit |
| `rover_configs/model.py` | frozen data: `RoverConfig`, `Bus`, `Node`, `Board`, `BoardSpec`, `CanClass`, `FrameLayout` |
| `rover_configs/can_parameters.py`, `node_parameters.py` | parameters of `can_bus`, `can_manager`, the supervisor and the board nodes; every board has its board node (`fr_board`, `shoulder_board`) |
| `rover_configs/command_mux_parameters.py` | `CommandMuxParameters`: parameters of the command mux `<board>_command_mux` in front of every board node |
| `rover_configs/consistency.py` | `ConsistencyCheck` |
| `rover_configs/launch_files.py` | `LaunchFiles`: the parameter files a launch file gives each node; the temporary ones it writes are removed when the launching process ends |
| `rover_configs/write_parameters.py` | writes the parameter file of every node, run by the build; a configuration that `ConsistencyCheck` finds a problem in (an id twice, a safe frame of the wrong length) stops the build and writes nothing |

The bytes of every frame, for codec writers, are in
[frame_examples.yaml](../../tests/unit/config/rover_configs/frame_examples.yaml).

| Step | Class | Result |
|---|---|---|
| read | `ConfigLoader` | `RoverConfig` (frozen); a missing key stops with key and file |
| ROS | `CanParameters`, `NodeParameters` | parameters of `can_bus`, `can_manager` and the board nodes, written by the build |
| hash | `ConfigHashes` | `{board: hash}` of every board whose `ready` rules name `$config_hash` |

A value written `to_be_confirmed` is still to be read from the hardware. It loads as `None`. The gear ratio comes from
`rover_description/config/rover_motors.yaml`, where it is a guess.

Every STM32 board (fr, fl, br, bl, wrist, base) is class `stm32`, the gripper is `stm32_servo` and the ODrives are
`odrive`. The board nodes (`fr_board`), `can_bus` and `can_manager` take the frames of those classes from the
parameter files of configs/. The launch of `rover_can_boards` adds each board's own `config_hash` from
`ConfigHashes` to its board node (`fr_board` gets fr's), and the heartbeat check compares it with the one the board
reports.

## Use

```python
from rover_configs import CanParameters, ConfigLoader

config = ConfigLoader().load()            # the installed share, or configs/ of the checkout
CanParameters(config).can_bus("can1")["devices"]
# ['wrist', 'shoulder', 'elbow', 'base', 'gripper']
```

In a launch file, the parameter file the build wrote for a node goes after the node's own settings:

```python
from rover_configs import LaunchFiles

parameters = [settings_file, LaunchFiles().node("shoulder_board")]
```

Encode or decode a frame. A field is named as in the message, such as `motor2.duty`, so pass the values with `**`:

```python
from rover_configs import ConfigLoader

config = ConfigLoader().load()
motors = config.frame("fl", "motors")
data = motors.encode(**{"motor2.duty": 0.5, "motor1.duty": -0.25, "sequence": 7})   # f4 01 06 ff 07
motors.decode(data)     # {'motor2.duty': 0.5, 'motor1.duty': -0.25, 'sequence': 7.0}
config.can_id("fl", "motors")                                                       # 0x49
```

The hash each board should report:

```python
from rover_configs import ConfigHashes

ConfigHashes.installed().all()   # {'fr': 28097, 'fl': 13968, ...}: every board that reports one
```

or `ros2 run rover_configs config_hashes`.

Find a tuned drive file:

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # share first, then configs/ of the checkout
```

## Test

```bash
rover test rover_configs
```

Suites: `src/tests/unit/config/rover_configs` (loader, config files, board nodes, node parameters, config hashes, data folder). The repository rule
`configs_check` loads `configs/` on every `rover check`.
