# Glossary

| Term | Meaning |
|---|---|
| Adapter | the node of a target that takes `mobility/effort_cmd` and returns `mobility/wheel_feedback` (real rover, Gazebo, Unity, mock) |
| Alarm | `mobility/guard` `alarm`: `NONE`, `ALARM`, `RETRACE`, `HOLD`; raised by the park supervisor |
| Auto tuner | the `autotune` node: one run that identifies, tunes, applies and verifies the PID gains |
| Body motion | the wanted velocity of the rover: x forward (m/s), y left (m/s), yaw rate (rad/s) |
| Brake | the controller holds the wheels still on the stopped setpoints (state `braking`, `braking_stale`) instead of cutting the effort |
| Control mode | `classic` (eight PIDs) or `dynamic` (with the add-ons of `dynamic.yaml`), set by `control_mode` |
| Crab | steering mode where all wheels point the same way and the rover moves sideways or diagonally |
| Drive state | `rover_msgs/DriveState` on `mobility/state`, the safety state of `wheel_controller` |
| Duty | the fraction of full power sent to a motor, from -1 to 1; the effort of the controller is a duty |
| E-stop | the software stop on `safety/estop`; true stops |
| Effort | the output of one loop, from -1 to 1, in `mobility/effort_cmd` |
| Explicit | steering mode where a steering rate moves one shared angle of all wheels |
| Feedback | measured steering angles and wheel speeds in `mobility/wheel_feedback` |
| Gate | the state in `swerve_kinematics` that lets commands move the rover; closed during an e-stop and after its release until a zero command |
| Guard | the safety filter of the dynamic mode: heat, roll-away and traction limits on the drive duty |
| Heat | the state of the guard's thermal model of a motor; 1 is the continuous rating held for long |
| Hold-off | the 0.7 s after a request during which the `estop` node refuses a release |
| Joint | one of the eight: `fl_steer`, `fr_steer`, `bl_steer`, `br_steer`, `fl_drive`, `fr_drive`, `bl_drive`, `br_drive` |
| Latched | published reliable, transient local, depth 1, so a late subscriber gets the last value |
| Park retreat | backing down the path just driven when a parked hold on a slope overheats, ended by gentler ground, a limit, or a drive command |
| Remote | `wheel_controller` runs no loops and sends the settings and an enable to loops elsewhere (Unity setpoint mode) |
| Setpoint | the wanted angle or speed of a joint, in `mobility/wheel_setpoints` |
| SIMC | the rules that turn a fitted model into PID gains (Skogestad) |
| Slip | a wheel or the whole rover moving differently from what the wheel speeds say |
| Slope term | the duty of the dynamic mode that holds the weight of the rover on a slope |
| Spot | steering mode that spins the rover in place |
| Stale | older than its timeout: feedback 0.2 s, setpoints 0.3 s, `cmd_vel` 0.5 s, e-stop 1.5 s |
| Swerve | four wheel steering where each wheel steers and drives |
| Target | what the stack drives: real rover, Gazebo, Unity or mock |
| Wheel | one of `fl`, `fr`, `bl`, `br`: a steering joint and a drive joint |
