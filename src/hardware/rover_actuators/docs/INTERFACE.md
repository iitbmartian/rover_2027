# The electronics interface

## Chain

```
drive_actuator -- drive_command (rover_msgs/DriveCommand) -->  rover_actuators
rover_actuators -- can/{fr,fl,br,bl}/tx -->  rover_can -- socketcan, 250 kbit now, 500 later -->  wheel boards -> motor drivers
wheel boards -> rover_can -- can/{fr,fl,br,bl}/rx --> rover_sensors
rover_sensors -- encoder_data_{FL,FR,BL,BR}, sensor_check_{fl..}, ls_{fl..} --> drive_sensor (rover_sensors)
drive_actuator -- mobility/applied_effort --> drive_sensor
```

Start both with `ros2 launch rover_bringup can_hardware.launch.py`, check that the channel is `can0`
(not the virtual `vcan0`), then start the drive stack. The electronics `can_controller` and `mobility_can` nodes
are not used with these nodes: do not run them, they would drive the same bus. Their own drive node must not run
either, it also publishes `drive_command`.

`drive_command` is eight frames of 2 bytes, each about 0.15 ms on a 500 kbit/s bus (0.3 ms at 250). At
100 commands a second that is about 12 % of a 500 kbit/s bus (24 % of 250). A flood of efforts is held to
one command per `drive_actuator.min_send_interval` (8 ms): at most 15 % (30 %).

| Topic | Type | Content |
|---|---|---|
| `drive_command` | `rover_msgs/DriveCommand` | stamped. `drive_direction`, `drive_pwm`, `explicit_direction`, `explicit_pwm`, four each. Index i goes to node FR, FL, BR, BL. True is positive duty, pwm is duty times 255 |
| `encoder_data_FL` .. | `rover_msgs/WheelEncoders` | one message per CAN frame, stamped when the kernel got it. `has_motor`: `steer_quad`, `drive_quad` (16 bit counter), currents. `has_sensor`: `steer_mag` (absolute angle, 12 bit, 4096 counts per turn), `steer_rate` (1/16 deg/s per count) |
| `sensor_check_fl` .. | `std_msgs/Int8MultiArray` | `[mag_ok, imu_ok]`, once per reply to the sensor check the `wheel_actuator` node asks for every `sensor_check_request.period`. Until a board replies, and with the period 0, both sensors are trusted. A sensor that is down is left out of the filter |
| `ls_fl` .. | `std_msgs/Int8MultiArray` | `[left, right]` limit switch, 1: pressed. Either one marks the wheel's limit, logged only otherwise |

CAN frames, to read `candump`: 11 bit id = node << 5 | type, little endian. Layouts, types and node ids are
settings (`config/wheels.yaml`, `config/arm.yaml`, `rover_sensors/config/wheels.yaml`, `rover_can/config/can_bus.yaml`). "Out" is to the board.

| Boards (node) | Type | Direction | Bytes |
|---|---|---|---|
| wheels FR 1, FL 2, BR 3, BL 4 | 0 | in | 8: steering count, drive count, steering current, drive current, 16 bit each |
| | 1 | in | 4: steering angle uint16 (12 bit), steering rate int16 |
| | 2 / 6 | out / in | heartbeat [a, b] / their sum, uint16 |
| | 3 / 3 | out / in | sensor check, no data / 4: AS5600 status (bit 5: magnet), BNO055 status, BNO055 ok, I2C errors |
| | 7, 8 | out | 2: [direction, PWM], steering and drive |
| | 10 | in | 2: [left, right] limit switch, on a change |
| wrist 9, link base 8, gripper 10 | 0 / 1 | out / in | heartbeat [a, b] / their sum: wrist uint16, base and gripper one byte |
| wrist, link base | 18 (0x12) | out | 4: [direction 1, PWM 1, direction 2, PWM 2] |
| wrist | 2 | in | 8: count 1, count 2, current 1, current 2, uint16 |
| link base | 2 | in | 6: count 1, count 2 (wraps at 5000), current, uint16 |
| | 10 | in | 2: [left, right] limit switch, on a change |
| gripper | 18 (0x12) | out | 3: [motor PWM, servo, motor direction (0: forward)] |
| | 20 (0x14) | out | start, no data: the board streams only after it |
| | 31 (0x1F) | out | sensor check, no data: a board not yet started answers with a readings frame. Off by default |
| | 2 | in | 5: count 1, count 2, current 1, current 2 (low bytes only), 0 |

## Wrist, link base and gripper

| Topic | Type | Content |
|---|---|---|
| `wrist_commands` | `rover_msgs/WristCommand` | `vel_l`, `vel_r`: -1 to 1 of full PWM, motor 1 and 2 |
| `base_commands` | `rover_msgs/BaseCommand` | `velocity`, `velocity_2`: -1 to 1, motor 1 and 2 |
| `gripper_commands` | `rover_msgs/GripperCommand` | `motor`: -1 to 1, `servo`: -1 to 1 of its range |
| `wrist_readings`, `base_readings`, `gripper_readings` | `rover_msgs/*Readings` | raw counts and currents |
| `ls_base` | `std_msgs/Int8MultiArray` | `[left, right]`, 1: pressed |

The wrist and the link base are each split: `wrist_actuator` and `base_actuator` (`rover_actuators`) take the
commands and send the heartbeat, `wrist_sensor` and `base_sensor` (`rover_sensors`) publish the readings and
`ls_base`. Received layouts are in `rover_sensors/config/arm.yaml`, sent ones in `config/arm.yaml` here.

A command has to keep coming: after `can_bus.command_timeout` (0.2 s) of silence the motors get zero PWM. The
gripper's board has no command timeout of its own, so the `gripper_actuator` node stops the motor and keeps the servo
where it was last commanded (`hold`); the driver's safe frame, used when that node is gone and at start, also
moves the servo to its middle. Each board is sent its heartbeat by the node that commands it. The wrist and link
base and gripper actuators show `heartbeat: sending`, `paused` or `off` in `diagnostics`, and `can_manager` reports a
board that does not answer.

The gripper and the ODrives are split: `gripper_sensor` and `odrive_sensor` (`rover_sensors`) read the boards,
`gripper_actuator` and `odrive_actuator` send to them. `gripper_sensor` shows whether the gripper is `streaming`. `odrive_status`
(`rover_msgs/OdriveStatus`) carries each ODrive's heartbeat and whether the axis is ready; without a ready status
younger than `heartbeat_timeout` the arm's commands are refused.

## What the board firmware still has to change

Found by reading the firmware, none of it tried on hardware.

| Boards | Change | Until then |
|---|---|---|
| wheels | motor and sensor frames every 50 ms or less instead of every 500 ms | the drive stack cannot drive the rover: `drive_sensor` drops a wheel after `source_timeout` (0.15 s) and the controller stops. The timeouts are not loosened for this |
| wrist, link base | give one of them another node id: both use 9 (here: wrist 9, base 8) | the base is not reached, and a base on the bus acts on the wrist's commands and answers its heartbeat |
| gripper | do not block while waiting for the start message, or accept only its own ids: it takes every frame of the bus and reads one only every 0.7 s | on a busy bus the start message is mostly missed |
| gripper | stop the motor when commands stop (as the others do after 200 ms): it only stops when the whole bus is silent | a lost Pi process leaves the motor running while other boards talk |
| gripper | send counts and currents whole, not only their low bytes | they wrap at 256 |
| link base, gripper | retry a failed CAN start | a power cycle |
| link base | pull resistors on the limit switch pins, if the wiring has none | switches may read at random |
| all | check the MCP2515 crystal: the wheel code assumes 8 MHz, the other boards' bit timing 16 MHz | a wrong one gives a wrong bit rate |
| all | check the direction pins and signs on a test stand | every direction and swap is a setting in the two `config/directions.yaml`, none verified |

## Bench test without the rover

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"
```

## Before every rover test

Run with the wheels off the ground and the controller disarmed.

1. **Every wheel board answers.** `./rover can status` (`can_manager`'s `diagnostics`) shows every board healthy. Turn each wheel by hand: only its
   `encoder_data` values change.
2. **No zeros at start.** `drive_sensor` logs `first non zero data` for all four wheels. Do not switch
   `startup_guard` off to get past a wheel that sends zeros.
3. **Angles are right.** After the steering zero, the angles in `mobility/wheel_feedback` follow the real
   wheels in direction and settle within about 0.2 s.
4. **No dropped samples.** `drive_sensor` does not warn about samples stamped far from the node clock.

## Steering zero

Point the wheels straight, run `ros2 param set /drive_sensor zero_steer all` (or `fl` ..), and copy the logged
offsets into `rover_sensors` `config/real_drive.yaml` under `wheels`.

## Known gaps

- By its code the wheel firmware stops the motors after 200 ms without a PWM command (not tried).
  `rover_can` also zeros them after its `command_timeout`.
- Motor currents are in `encoder_data` but not passed on to `mobility/wheel_feedback`.
- There is no hardware e-stop in this software.

## Open questions

Each has a guess in a `config/real_drive.yaml` (here or `rover_sensors`) or the model, and is one setting to change.

| # | Question | Guess now |
|---|---|---|
| Q2 | Does the wheel firmware stop the motors when commands stop? | its code does, after 200 ms; not tried |
| Q3 | Drive encoder counts per wheel turn, gear ratios, motor constants, deadband, maximum duty, bus voltage | 1024 counts, 24 V, ratio 50 drive and 100 steering, deadband 0.05, maximum 0.9 |
| Q4 | Real steering range, and which way positive counts turn | 90 degrees each way, left positive |
| Q5 | For each motor: does positive duty move the joint the way its encoder counts up? | yes |
| Q6 | Which joystick and which axis and button layout? Is a dead man wanted? | Xbox style, dead man on LB |
| Q7 | Real wheelbase, track and wheel radius. The electronics code assumes 0.90 by 0.70 m | model values, 0.745 by 0.436 m, radius 0.150 m |
| Q8 | Is there a hardware e-stop, and should ROS see it? | software e-stop only |
| Q15 | Gains on the rover | simulator gains, lower drive gains |
| Q16 | Send rate of the motor and sensor frames, and their delay | 20 Hz or more, 100 Hz control. The firmware sends at 2 Hz today |
| Q18 | Is `direction` true forward on every motor? | yes |
| Q19 | Steering quadrature counts per turn (the absolute angle is 12 bit, the rate 1/16 deg/s per count) | 256 counts |
| Q21 | Is the CAN node id shifted by 5 or 6 bits in the wheel firmware? | 5 |
| Q22 | Real break away duty of each motor | 0.05 |
| Q23 | Does parked steering hunt on the noise of the absolute angle? | steering deadzone 0.007 rad |
| Q24 | Do the boards send nothing before their first reading, and can they report the applied duty? | not yet |
