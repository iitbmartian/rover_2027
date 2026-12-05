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
| `gripper_sensor` | gripper | `can/gripper/rx` | `gripper_readings`, `diagnostics`: ERROR while not streaming |
| `odrive_sensor` | shoulder and elbow ODrives | `can/{shoulder,elbow}/rx` | `odrive_status` (per heartbeat, and once when a ready axis goes silent), `diagnostics` |
| `drive_sensor` | the reading half of the real drive adapter (Python) | `encoder_data_*`, `sensor_check_*`, `ls_*`, `mobility/applied_effort` | `mobility/wheel_feedback`, `mobility/joint_states` |

Sensor nodes send nothing to a bus, and do not judge the heartbeat replies: `can_manager` of `rover_can` does.
The board nodes start with `rover_bringup`'s `can_hardware.launch.py`, `drive_sensor` with its
`mobility.launch.py domain:=real`.

## Boards

- Settings and received layouts are in `config/wheels.yaml` and `config/arm.yaml`; the sending side's are in
  `rover_actuators`.
- `diagnostics` has one status `<node>: <board>` per board: `board`, `decoded`, `ignored` (short or unreadable
  frames, WARN while new ones come), `refused` (always 0).

### Wheel boards

- Every motor, sensor and limit frame is published when it arrives, stamped (`encoder_data`) with the time
  the kernel got it. Nothing is repeated, so a silent board gives silent topics. `has_motor` and
  `has_sensor` say which fields of `rover_msgs/WheelEncoders` are filled.
- `sensor_check_<w>` is `[mag_ok, imu_ok]`, once per reply to the check `wheel_actuator` asks for, `ls_<w>` is
  `[left, right]` limit switch, each 0 or 1.
- The status also shows the last sensor check; WARN on a steering sensor fault, ERROR `disabled: <error>` for a
  board no longer read after an error (the others go on).

## Drive sensor

`drive_sensor` turns wheel counts into `mobility/wheel_feedback` and `mobility/joint_states`: steering filter,
wheel speed, sensor health, limit switches, steering zero. A change of a wheel's sensor health is warned about at most
once a second per wheel, so a noisy sensor line does not fill the log.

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

## Directions and swaps

Every two way choice about what is read is in `config/directions.yaml` (what is sent: the file of the same name
in `rover_actuators`). Change the file and restart; as it is, it changes nothing.

| Node | Setting | `true` / `false` |
|---|---|---|
| `drive_sensor` | `wheels.<w>.steer_magnet.invert`, `.steer_counter.invert`, `.steer_gyro.invert` | `true`: that steering sensor counts the other way |
| `drive_sensor` | `wheels.<w>.drive_counter.invert` | `true`: wheel speed and angle change sign |
| `wheel_sensor`, `base_sensor` | `<w>.swap_limit_switches`, `swap_limit_switches` | `true`: left and right exchanged in `ls_<w>`, `ls_base` |
| `wheel_sensor`, `base_sensor` | `<w>.limit_pressed_is_one`, `limit_pressed_is_one` | `false`: a pressed switch reads 0 |

The old `joints.<joint>.sign` stops `drive_sensor` with a message.

**Warning, steering.** The motor's `invert` (`rover_actuators`) and the three `steer_*` readings
(`rover_sensors`) are set separately, and a wrong pair cannot be told from a rewired board. The steering loop
then drives the wheel away from its target to its mechanical end. **Nothing in software stops it**: a pressed
steering limit switch only sets `LIMIT_SWITCH` in `mobility/wheel_feedback` and writes a log line, no node
reacts to it. After any change: wheels off the ground, e-stop in reach, turn one wheel by hand and check that its
angle counts up to the left, then give one small steering command and check that the wheel stops at the target.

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
