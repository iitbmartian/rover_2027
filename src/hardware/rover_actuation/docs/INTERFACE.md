# The electronics interface

## Chain

```
can_adapter  -- drive_command (rover_msgs/DriveCommand) -->  rover_actuation
rover_actuation -- can/{fr,fl,br,bl}/tx -->  rover_can -- socketcan, 250 kbit now, 500 later -->  wheel boards -> motor drivers
wheel boards -> rover_can -- can/{fr,fl,br,bl}/rx --> rover_actuation
rover_actuation -- encoder_data_{FL,FR,BL,BR}, sensor_check_{fl..}, ls_{fl..} --> can_adapter
```

Start both with `ros2 launch rover_actuation can_hardware.launch.py`, check that the channel is `can0`
(not the virtual `vcan0`), then start the drive stack. The electronics `can_controller` and `mobility_can` nodes
are not used with this adapter: do not run them, they would drive the same bus. Their own drive node must not run
either, it also publishes `drive_command`.

| Topic | Type | Content |
|---|---|---|
| `drive_command` | `rover_msgs/DriveCommand` | stamped. `drive_direction`, `drive_pwm`, `explicit_direction`, `explicit_pwm`, four each. Index i goes to node FR, FL, BR, BL. True is positive duty, pwm is duty times 255 |
| `encoder_data_FL` .. | `rover_msgs/WheelEncoders` | one message per CAN frame, stamped when the kernel got it. `has_motor`: `steer_quad`, `drive_quad` (16 bit counter), currents. `has_sensor`: `steer_mag` (absolute angle), `steer_rate` |
| `sensor_check_fl` .. | `std_msgs/Int8MultiArray` | `[mag_ok, imu_ok]`. A sensor that is down is left out of the filter |
| `ls_fl` .. | `std_msgs/Int8MultiArray` | `[limit switch, reserved]`, logged only |

CAN frames, to read `candump`: 11 bit id = node << 5 | type, little endian, nodes FR 1, FL 2, BR 3, BL 4.
Types: 0 motor data, 1 sensor data, 2 heartbeat, 6 heartbeat reply, 7 steering pwm, 8 drive pwm, 10 limit switch.

## Bench test without the rover

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"
```

## Before every rover test

Run with the wheels off the ground and the controller disarmed.

1. **Every wheel board answers.** The `diagnostics` of `rover_can` and `rover_actuation` report no silent board. Turn each wheel by hand: only its
   `encoder_data` values change.
2. **No zeros at start.** `can_adapter` logs `first non zero data` for all four wheels. Do not switch
   `startup_guard` off to get past a wheel that sends zeros.
3. **Angles are right.** After the steering zero, the angles in `mobility/wheel_feedback` follow the real
   wheels in direction and settle within about 0.2 s.
4. **No dropped samples.** `can_adapter` does not warn about samples stamped far from the node clock.

## Steering zero

Point the wheels straight, run `ros2 param set /can_adapter zero_steer all` (or `fl` ..), and copy the logged
offsets into `config/real_drive.yaml` under `wheels`.

## Known gaps

- It is not known whether the wheel firmware stops the motors on silence. `rover_can` zeros them after its
  `command_timeout`, but cannot once it is dead.
- Motor currents are in `encoder_data` but not passed on to `mobility/wheel_feedback`.
- There is no hardware e-stop in this software.

## Open questions

Each has a guess in `config/real_drive.yaml` or the model, and is one setting to change.

| # | Question | Guess now |
|---|---|---|
| Q2 | Does the wheel firmware stop the motors when commands stop? | unknown |
| Q3 | Drive encoder counts per wheel turn, gear ratios, motor constants, deadband, maximum duty, bus voltage | 1024 counts, 24 V, ratio 50 drive and 100 steering, deadband 0.05, maximum 0.9 |
| Q4 | Real steering range, and which way positive counts turn | 90 degrees each way, left positive |
| Q5 | For each motor: does positive duty move the joint the way its encoder counts up? | yes |
| Q6 | Which joystick and which axis and button layout? Is a dead man wanted? | Xbox style, dead man on LB |
| Q7 | Real wheelbase, track and wheel radius. The electronics code assumes 0.90 by 0.70 m | model values, 0.745 by 0.436 m, radius 0.150 m |
| Q8 | Is there a hardware e-stop, and should ROS see it? | software e-stop only |
| Q15 | Gains on the rover | simulator gains, lower drive gains |
| Q16 | Send rate of the motor and sensor frames, and their delay | 20 Hz or more, 100 Hz control |
| Q18 | Is `direction` true forward on every motor? | yes |
| Q19 | Units of the steering sensors, quadrature counts per turn, and is the full 12 bit angle sent? | 8 bit counts |
| Q21 | Is the CAN node id shifted by 5 or 6 bits in the wheel firmware? | 5 |
| Q22 | Real break away duty of each motor | 0.05 |
| Q23 | Does parked steering hunt with the 8 bit angle? | steering deadzone 0.007 rad |
| Q24 | Do the boards send nothing before their first reading, and can they report the applied duty? | not yet |
