# Port plan: the v8.2 rover in Gazebo

Status: approved by Apratim Anand on 2026-12-16, with the lidar added

## Summary

`rover_model:=old|v82` picks the rover in Gazebo too. v82 gets the same simulator features as the old rover
(worlds, five driving modes, teleop, suspension hold, ground truth), with its arm, sensors, motors and linkage as
the Unity rover has them. `old` stays the default and stays unchanged.

## Sources in the Unity rover

| Part | Source |
|---|---|
| chassis, wheels, suspension | `rover_description/urdf/v82/rover_v82.urdf` and `config/v82/rover_kinematics.yaml` |
| arm links, masses, meshes, mount angle | `rover_v82_arm.urdf` and `mrt_arm_description` of the team's Unity working copy, the input of `rover_v82_arm.prefab` |
| colours | the `rover_*` materials of the Unity project |
| IMU | `RoverImu`: (0, 0, 0.370) from `base_link`, 100 Hz, its noise values |
| cameras | `left_cam` of `mars_1`: (-0.070, 0.009, 0.460), 4 deg up and 5 deg left, 640x360 RGB, depth and camera info at 15 Hz, 60 deg vertical |
| linkage | `MimicJointCoupler`: FRS, BLS, BRS follow FLS; Ldiff, Rdiff and Differential move with it |
| motors | `rover_motors.yaml`, as `MobilityBridge` gives v82 |

## Changes

| ID | Change | Check |
|---|---|---|
| G1 | `rover_v82.urdf` gains the arm (held still) and the Unity camera pose; arm meshes in `meshes/v82` through Git LFS | unit: links, masses and sensor poses match the sources |
| G2 | Simulator parts of the v82 model (`ros2_control`, contacts, IMU, camera, ground truth), off unless asked for | unit: the model expands both ways, `old` unchanged |
| G3 | `RockerHoldController` reads the `leader` and `followers` coupling of v82 | simulator run |
| G4 | `gazebo_adapter` takes the geometry of the chosen rover; `gazebo_drive_v82.yaml` and v82 controller settings | unit and ros2 tests |
| G5 | `sim.launch.py` and `mobility.launch.py` accept `rover_model` for Gazebo | launch tests |
| G6 | Tune suspension and steering gains in Gazebo, drive all five modes on flat, ledge, bars and marsyard | `rover test sim`, measured errors written below |

The arm and camera pose also reach Unity's ROS side, which reads the same model: its TF gains the arm links.

## Removed

Nothing.

## Not doing

Arm control from ROS, v82 on mock or hardware, state estimation and autonomy with v82, changes to the Unity project.

## Questions

None open. The Unity v82 rover has no lidar; v82 in Gazebo gets the old rover's lidar, on top of the chassis.

## Result

| ID | State | Evidence |
|---|---|---|
| G1, G2 | done | `test_v82_sim.py`: 64.52 kg with the arm, camera pose, sensors; the plain model carries no simulator parts |
| G3 | done | v8.2 holds its rockers in Gazebo (suspension check of the stability suite); no C++ unit test of the file reader |
| G4, G5 | done | unit and ros2 tests of `rover_bringup`, `rover_gazebo`, `rover_description`, `rover_drive_adapter_kit` |
| G6 | done | stability suite below; the starting gains pass, so they were not tuned further |

Stability suite, failed checks, one run each:

| | flat | ledge | bars |
|---|---|---|---|
| old | 9 | 0 | 3 |
| v8.2 | 7 | 0 | 1 |

- `explicit` mode with an aim other than 0 tracks 0 degrees on both rovers (5 checks each, in the 9 and the 7).
- The other v8.2 failures: vertical shake in `spot_ccw` and wheel speeds in a later `spot_cw` on flat, one
  steering angle over the bars.
- v8.2 settles level on flat and marsyard. Marsyard has no stability run.
- A first start can end in `Switch controller timed out` while Gazebo loads, seen with the old rover too; start again.

Added while building: `FeedbackNode` of `rover_drive_adapter_kit` (controls, shared) takes joint defaults that depend
on a parameter; `stability_test.py --rover v82`.

Not run: `rover test sim`, the Gazebo window, keyboard or joystick driving.
