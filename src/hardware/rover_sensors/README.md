# rover_sensors

Everything the rover reads: the frames of the CAN boards turned into reading topics. Sending to the
boards is `rover_actuators`; `rover_can` owns the bus. Sensor drivers of their own (IMU, GPS and
others) come later and are not implemented yet.

**Nothing here has been run on the hardware.**

| Node | Boards | In | Out |
|---|---|---|---|
| `wheel_sensor` | the four wheel boards | `can/{fr,fl,br,bl}/rx` | `encoder_data_{FR,FL,BR,BL}`, `sensor_check_{w}`, `ls_{w}`, `diagnostics` |
| `wrist_sensor` | wrist | `can/wrist/rx` | `wrist_readings`, `diagnostics` |
| `base_sensor` | link base | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` |

Sensor nodes send nothing to a bus, and do not judge the heartbeat replies: `can_manager` of `rover_can` does.

## Wheel boards

- Every motor, sensor and limit frame is published when it arrives, stamped (`encoder_data`) with the time
  the kernel got it. Nothing is repeated, so a silent board gives silent topics. `has_motor` and
  `has_sensor` say which fields of `rover_msgs/WheelEncoders` are filled.
- `sensor_check_<w>` is `[mag_ok, imu_ok]`, once per reply to the check `wheel_actuator` asks for, `ls_<w>` is
  `[left, right]` limit switch, each 0 or 1.
- `diagnostics` has one status `wheel_sensor: <w>` per board: `board`, `decoded`, `ignored` (short or
  unreadable), `refused` (always 0) and the last sensor check. WARN on a steering sensor fault or new ignored
  frames, ERROR `disabled: <error>` for a board no longer read after an error (the others go on).

## Wrist and link base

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

## Nodes

| Node | Boards | In | Out |
|---|---|---|---|
| `gripper_sensor` | gripper | `can/gripper/rx` | `gripper_readings`, `diagnostics`: ERROR while not streaming |
| `odrive_sensor` | shoulder and elbow ODrives | `can/{shoulder,elbow}/rx` | `odrive_status` (per heartbeat, and once when a ready axis goes silent), `diagnostics` |

The CAN launch of `rover_actuators` starts them.

## Run

```bash
./rover build rover_sensors
./rover test rover_sensors
```

Topics are listed in `contract.yaml`.
