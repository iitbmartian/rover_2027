# The electronics interface

## Chain

```
can_adapter  -- drive_command (can_interfaces/DriveCommand) -->  mobility_can
mobility_can -- CAN frames -->  can_controller -- socketcan, 500 kbit -->  wheel boards -> motor drivers
wheel boards -> can_controller -> mobility_can -- encoder_data_{FL,FR,BL,BR} --> can_adapter
                                   mobility_can -- sensor_check_{fl..}, ls_{fl..} --> can_adapter
```

Start `can_controller` and `mobility_can` of the electronics packages, check that `can_controller` uses `can0`
(not the virtual `vcan0`), then start the drive stack. Their own drive node must not run, it also publishes
`drive_command`.

Do not run `rover_can` next to `can_controller` and `mobility_can`: it would send zero PWM between their commands.

| Topic | Type | Content |
|---|---|---|
| `drive_command` | `can_interfaces/DriveCommand` | `drive_direction`, `drive_pwm`, `explicit_direction`, `explicit_pwm`, four each. Index i goes to node FR, FL, BR, BL. True is positive duty, pwm is duty times 127 |
| `encoder_data_FL` .. | `can_interfaces/MobilityDataFL` .. | `explicit_mag_fl` (absolute angle), `explicit_quad_fl`, `explicit_imu_fl` (steering rate), `drive_quad_fl` (signed 16 bit counter), republished at 20 Hz |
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

`mobility_can` republishes stored values, so these failures are invisible to the software. Run with the wheels
off the ground and the controller disarmed.

1. **Every wheel board answers.** No `may be screwed` heartbeat message in `mobility_can`. Turn each wheel by
   hand: only its `encoder_data` values change. A dead board keeps repeating its last values.
2. **No zeros at start.** `can_adapter` logs `first non zero data` for all four wheels. Do not switch
   `startup_guard` off to get past a wheel that sends zeros.
3. **Angles are right.** After the steering zero, the angles in `mobility/wheel_feedback` follow the real
   wheels in direction and settle within about 0.2 s.

## Steering zero

Point the wheels straight, run `ros2 param set /can_adapter zero_steer all` (or `fl` ..), and copy the logged
offsets into `config/real.yaml` under `wheels`.

## Known gaps on the electronics side

- No command watchdog in `mobility_can`, and it is not known whether the wheel firmware stops the motors.
- Data has no time stamps and is republished at 20 Hz, so a dead board looks alive.
- Zeros are published before the first frame (handled by `startup_guard`).
- Motor currents are decoded but not published.
- There is no hardware e-stop in this software.

## Open questions

Each has a guess in `config/real.yaml` or the model, and is one setting to change.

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
| Q16 | Rate and delay of fresh feedback | 20 Hz data, 100 Hz control |
| Q18 | Is 127 or 255 full duty, and is `direction` true forward on every motor? | 127, yes |
| Q19 | Units of the steering sensors, quadrature counts per turn, and is the full 12 bit angle sent? | 8 bit counts |
| Q20 | Can `mobility_can` publish on receive, with a time stamp, and publish the heartbeat state? | no |
| Q21 | Is the CAN node id shifted by 5 or 6 bits in the wheel firmware? | 5 |
| Q22 | Real break away duty of each motor | 0.05 |
| Q23 | Does parked steering hunt with the 8 bit angle? | steering deadzone 0.007 rad |
| Q24 | Can the electronics side send nothing before the first frame, and publish currents and applied duty? | not yet |
