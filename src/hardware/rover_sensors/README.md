# rover_sensors

Everything the rover reads: the frames of the CAN boards turned into reading topics. Sending to the
boards is `rover_actuators`; `rover_can` owns the bus. Sensor drivers of their own (IMU, GPS and
others) come later and are not implemented yet.

**Nothing here has been run on the hardware.**

## Layout

| Folder | Holds |
|---|---|
| `src/<name>_node.cpp` | one component and executable each, class `rover_sensors::<Name>Node` |
| `src/*_logic.cpp`, `include/rover_sensors/` | logic without ROS, and `board_reader.hpp`: one board's rx topic, frame counts and diagnostics entry |
| `rover_sensors/` | Python modules |
| `config/` | settings and the layouts of **received** frames |

The byte codec and the helpers shared with the sending side are `rover_can`'s `rover_can_codec`.

## Nodes

| Node | Does |
|---|---|
| `drive_sensor` | the reading half of the real drive adapter: wheel counts to `mobility/wheel_feedback` and `mobility/joint_states`, steering filter, wheel speed, sensor health and limit switches, steering zero. Python |

`rover_sensors.feedback.FeedbackNode` (joint mapping `joints.<joint>.*`, source timeout, feedback out) is also the
base of the simulated targets' adapters in `rover_actuators`. The effort in the feedback is what `drive_actuator`
published last on `mobility/applied_effort`; NaN when there is none within `applied_effort_timeout`.
Every `encoder_data` sample is used, at the time in its header. `backend: dryrun` subscribes nothing.
Parameters are in `config/real_drive.yaml`, names in `rover_can/config/can_topics.yaml`.

### Feedback timing

With `feedback_on_complete`, `wheel_feedback` is published once for every complete set: new motor and sensor data
from all four wheels, so its rate follows the boards (the slower of the two frames). When no set completes for
`feedback_max_wait`, the timer publishes what is fresh at `update_rate`. The commands are sent by `drive_actuator`, on its own timer.
A steering angle is dropped when either part it needs is older than `source_timeout`. A sample stamped more than
`max_stamp_offset` from the node clock is dropped and warned about.

### Steering zero

With the wheels straight: `ros2 param set /drive_sensor zero_steer all` (or `fl` ..), then copy the logged offsets
into `config/real_drive.yaml` under `wheels`.

## Run

```bash
./rover build rover_sensors
./rover test rover_sensors
```

Topics are listed in `contract.yaml`.
