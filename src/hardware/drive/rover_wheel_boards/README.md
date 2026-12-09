# rover_wheel_boards

The code of the four wheel boards' configuration: it loads the values from
[configs/](../../../../configs/README.md), composes node parameters and writes the firmware header. The values
themselves live in configs/: the final wheel frames in `can/classes/wheel.yaml`, node ids, chips and crystals
in `can/nodes.yaml`, calibration in `boards/{fr,fl,br,bl}.yaml`.

| File | Holds |
|---|---|
| `rover_wheel_boards/board_config.py` | `WheelConfig`, `BoardConfig`, `FrameLayout`, `FieldLayout` |
| `rover_wheel_boards/config_loader.py` | `ConfigLoader`: reads configs/ through rover_configs; a missing value stops with its key and file |
| `rover_wheel_boards/parameter_composer.py` | `ParameterComposer`: node parameters for the final frames |
| `rover_wheel_boards/header_writer.py` | `HeaderWriter`: the C header of one board |

The bytes of every frame, for codec writers, are in
[frame_examples.yaml](../../../tests/unit/hardware/drive/rover_wheel_boards/frame_examples.yaml).

![ConfigLoader reads the YAML; ParameterComposer feeds the ROS nodes; HeaderWriter writes the header and board.yaml unless a value is to be confirmed; SettingsCheck compares them](diagrams/one_source.svg)

| Step | Class | Result |
|---|---|---|
| read | `ConfigLoader` | `WheelConfig` (frozen); a missing key stops with key and file |
| ROS | `ParameterComposer` | parameters of `wheel_actuator`, `wheel_sensor`, `can_bus`, `can_manager` |
| firmware | `HeaderWriter` | `board_config.h` and `board.yaml` in one board folder, names as `src/tests/support/boards` expects |
| check | `SettingsCheck` of the board framework | header, `board.yaml` and YAML agree |

A value written `to_be_confirmed` is still to be read from the hardware. It loads as `None`, and the header writer
refuses a board that has one. The gear ratio comes from `rover_description/config/rover_motors.yaml`, where it is a
guess.

The wheel boards run class `wheel`. The wheel nodes, `can_bus` and `can_manager` take its frames from the parameter
files of configs/; `can_hardware.launch.py` adds each board's `config_hash` from `ParameterComposer` to `wheel_sensor`.

## Use

In a launch file, after the node's own YAML:

```python
from rover_wheel_boards.parameter_composer import ParameterComposer

parameters = [node_yaml, ParameterComposer.installed().for_node("wheel_sensor")]
```

Encode or decode a frame:

```python
from rover_wheel_boards.config_loader import ConfigLoader

config = ConfigLoader().load()
data = config.frame("motors").encode(drive=0.5, steer=-0.25, sequence=7)   # f4 01 06 ff 07
can_id = config.can_id("fl", "motors")                                     # 0x049
```

Generate a board folder (header and `board.yaml`):

```bash
rover build rover_wheel_boards
ros2 run rover_wheel_boards write_board_header fr build/firmware/stm32/wheel_fr
```
