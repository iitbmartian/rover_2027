# rover_sensors

Everything the rover reads: the frames of the CAN boards turned into reading topics. Sending to the
boards is `rover_actuators`; `rover_can` owns the bus. Sensor drivers of their own (IMU, GPS and
others) come later and are not implemented yet.

**Nothing here has been run on the hardware.**

| Node | Board | In | Out |
|---|---|---|---|
| `wrist_sensor` | wrist | `can/wrist/rx` | `wrist_readings`, `diagnostics` |
| `base_sensor` | link base | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` |

They send nothing to a bus; whether a board answers its heartbeat is reported by `can_manager` of `rover_can`.
`diagnostics` has one status `<node>: <board>` with `decoded`, `ignored` (short or unreadable frames, WARN) and
`refused` (always 0). Settings are in `config/arm.yaml`, the sending side's in `rover_actuators`. All start with
`rover_actuators`' `can_hardware.launch.py` (argument `arm_sensor_params`).

## Layout

| Folder | Holds |
|---|---|
| `src/<name>_node.cpp` | one component and executable each, class `rover_sensors::<Name>Node` |
| `src/*_logic.cpp`, `include/rover_sensors/` | logic without ROS, and `board_reader.hpp`: one board's rx topic, frame counts and diagnostics entry |
| `rover_sensors/` | Python modules |
| `config/` | settings and the layouts of **received** frames |

The byte codec and the helpers shared with the sending side are `rover_can`'s `rover_can_codec`.

## Run

```bash
./rover build rover_sensors
./rover test rover_sensors
```

Topics are listed in `contract.yaml`.
