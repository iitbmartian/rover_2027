# Targets

Mock, Gazebo and the real rover run the same drive stack. Unity joins the same way. Only the adapter and its
settings file differ.

```
teleop or navigation -> cmd_vel -> swerve_kinematics -> wheel_controller -> effort_cmd -> ADAPTER -> actuators
                                          ^                    ^                            |
                                          +--- wheel_feedback and joint_states <------------+
```

## Which file holds what

| File | Holds |
|---|---|
| `rover_description/config/rover_limits.yaml` | speeds, turn radius, steering range. A target may only lower them. Full stick or key means the target's own top speed |
| `rover_mobility/config/mobility.yaml`, `rover_teleop/config/teleop.yaml` | settings shared by every target |
| the target's file (`mock.yaml`, `gazebo_mobility.yaml`, `real.yaml`) | its adapter, and what it overrides |
| `rover_bringup/config/names.yaml` | topic and service names, applied as remaps |

## Units

| Where | Units |
|---|---|
| operator input (keys, sticks) | -1 to 1, scaled by the limits |
| `cmd_vel`, wheel setpoints, feedback, odometry, TF | SI (REP 103), as ROS tools and Nav2 require |
| `mobility/effort_cmd` | -1 to 1 per joint, the same on every target |
| actuator command | the target's own, made by its adapter from the effort |

An adapter rescales the effort with `deadband` and `max_duty` (one joint: `joints.<joint>.deadband`), then turns
it into its own command: a motor model to joint torque in a simulator, direction and PWM on the rover. Encoder
counts, signs and offsets (`joints.<joint>.sign`, `cmd_sign`, `offset`) are applied there too, so nothing above
the adapter depends on the target.

## Adding a target, such as Unity

1. Make an adapter node from `rover_drive_io.adapter.AdapterNode`. It gets `mobility/effort_cmd` with a watchdog
   and publishes `mobility/wheel_feedback` and `mobility/joint_states`: steering angle positive to the left,
   wheel speed positive forward, rad and rad/s, joints `fl_steer` to `br_drive`. Fill `pos`, `vel`, then call
   `publish_feedback()`. Send `self.duty(joint, effort)` to the actuator and zero on exit.
2. Write its settings file, listing every parameter of the adapter.
3. Add one line to `DOMAINS` in `mobility.launch.py`.
4. Add it to `test_parameter_files.py` and run the acceptance drive, `ros2 run rover_tests scripted_drive.py`.

The wheel loops run in `wheel_controller`, in ROS. A target does not get its own copy of them.

## Rules for new work

- A value an operator may change is a parameter with a safe default in code, and is listed in a yaml file.
- A limit lives in `rover_limits.yaml` only.
- Topic names are relative in code and renamed by remapping, not by a parameter per topic.
- Anything that differs between targets belongs in the adapter or its file, not in a shared node.
- Fixed by physics, a protocol or a message definition: a named constant in code.

## Not done yet

- State estimation reads the simulator's `joint_states`, so it works in Gazebo only.
- Navigation and SLAM have their own copies of the turn radius and footprint, and do not read `names.yaml`.
- Navigation's goal cancel and the steering mode the pipeline sets use the default names.
- The real rover has no startup for its model, sensors or autonomy yet.
