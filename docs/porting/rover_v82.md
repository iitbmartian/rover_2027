# Port plan: the v8.2 rover in Unity

Status: approved by Apratim Anand on 2026-12-15

## Summary

The team's Unity working copy holds a new rover (v8.2, 64 kg with the arm). This plan brings it into
`rover_unity` beside the present rover, selects between them with `rover_model:=old|v82`, runs the full control loop
in lockstep with the link emulator and tunes gains for it. The Unity scripts here are newer than the ones beside the
new rover, so only the rover and its suspension coupler come over. The arm is imported and held still.

## Before and after

Before: one rover in `mars_1` (wheel radius 0.150 m, track 0.44 m), one geometry file, one set of gains, and a motor
model with placeholder gearing.

After: two rovers in `mars_1`, one active at Play. ROS announces the choice on `unity/rover_model` (latched), so one
launch argument picks geometry, robot model, gains and the Unity rover. `old` is the default.

## Skeleton

```
src/
├── simulation/rover_unity/
│   ├── project/Assets/
│   │   ├── PreFabs/rover_v82_arm.prefab        new, with the meshes and materials it uses
│   │   ├── Scripts/CoupledDiff/
│   │   │   ├── MimicJointCoupler.cs            new (suspension)
│   │   │   └── RoverSelector.cs                new, activates one rover at Play
│   │   ├── Editor/PlayFromCommandLine.cs       from ekf-testing (headless runs)
│   │   └── Scenes/mars_1.unity                 both rovers, each with its cameras
│   ├── project/Tools/DriveCheck/drive_check.py new, scripted drive and score
│   ├── config/unity_drive_v82.yaml             new, gains for v82 only
│   └── rover_unity/                            adapter announces unity/rover_model
├── description/rover_description/              (shared area)
│   ├── config/v82/rover_kinematics.yaml        new
│   └── urdf/v82/ + meshes/v82/                 new, with imu and camera frames
└── bringup/rover_bringup/launch/mobility.launch.py   rover_model argument
```

| Test | Cases | Where |
|---|---|---|
| `rover_model` picks the files | unknown value and a target other than Unity refused, `old` unchanged | unit, `rover_bringup` |
| v82 geometry | signs, radius and wheel positions match the URDF | unit, `rover_description` |
| Adapter announces the model | a late subscriber still gets it | ros2, `rover_unity` |
| Unity selects a rover | without ROS the default, a second different choice refused | headless run, outside CI |
| Drive calibration | ackermann, crab, spot, explicit, brake | `drive_check.py` in lockstep, outside CI |

## Changes

| ID | Phase | Change | Why | Risk | Check |
|---|---|---|---|---|---|
| S1 | 1 | Import the v8.2 rover and arm prefab, meshes, materials and `MimicJointCoupler` | the new rover | suspension coupler is new | headless run: settles, drives, turns, climbs a step |
| S2 | 2 | v82 geometry, robot model and `rover_model` | ROS must match the rover | wrong sign or size in the geometry | unit tests, both values launch |
| S3 | 2 | `RoverSelector` and `unity/rover_model` | one argument sets both sides | a rover chosen after Play starts | headless run |
| S4 | 2 | v82 motor model uses the values of `rover_motors.yaml` | closer to the real rover | behaviour differs from `old` | drive check |
| S5 | 3 | Headless Unity with `lockstep:=true link:=rover` | the full loop with the rover's link | editor version and timing | loop runs from teleop to wheel feedback |
| S6 | 4 | Tune v82 gains | lighter rover (64 kg against 107 kg), other motors | gains rest on estimated masses | v82 tracks at least as well as `old` |

## Decisions

| Question | Answer |
|---|---|
| Base branch | `mob-pid-fixes`, work on `sim-unity-new-rover` |
| Arm | imported and held only |
| Where the switch applies | Unity only; mock, Gazebo and real stay as they are |
| Motors of v82 in Unity | the datasheet values of `rover_motors.yaml` |
| Gains | tuned in Unity for v82, `old` keeps its own |

Assumptions: the arm end of v8.2 is the front. Masses and joint limits of the model are CAD estimates.

## Removed

Nothing.

## Not doing

Arm control from ROS, the v8.2 rover in Gazebo (since planned in [rover_v82_gazebo.md](rover_v82_gazebo.md)), mock or on
hardware, lidar.

## Questions

None.

## Added after approval

2026-12-15: one `.gitattributes` line stores the generated mesh assets of v8.2 in Git LFS; 31 of them are over the
2 MB limit. A root file, so it affects everyone.

## Result

| Phase | State | Evidence |
|---|---|---|
| 1 | done | headless Unity 6000.1.17f1: v8.2 settles, drives 2.6 m in 6 s at 0.5 m/s commanded, turns, climbs a 7 cm step |
| 2 | done | `rover test unit` and `ros2` pass for `rover_bringup`, `rover_description`, `rover_unity`; both `rover_model` values launch |
| 3 | done | `lockstep:=true link:=rover` runs the whole `drive_check` course headless, about 0.56x real time |
| 4 | done | steer gains kp 14, ki 3, kd 0.1, i_limit 1; flat-ground steer rms 0.009 to 0.050 rad against 0.003 to 0.035 for `old` |

Seen in phase 1: the suspension coupler of v8.2 is off by up to 7.9 deg while turning.

Phase 4: the back-left steering of v8.2 stayed at 0.05 rad whatever the gains. The convex hull of the imported chassis
(`base_link`) blocked the steering link in one direction (44.5 N m held against the 45 N m limit). Fixed in
`RoverDriveController.IgnoreParentContact`: a steering assembly ignores the colliders of every link above it. Then the
gains: kp 3 gave crab rms 0.09 and spot 0.11, kp 8 about the same before the fix, kp 14 gives 0.045 and 0.049.
Crab and spot stay about twice the error of `old` (0.013, 0.026), with the steering end error under 0.02 rad.

Added after approval (2026-12-15): `-flatGround` in `RoverSelector`, `CommandLineOptions.cs` from `ekf-testing`,
`estimation:=true` refused with v82. Not checked: the Unity log lines "referenced script (Unknown) is missing" and the
Assimp `libdl.so` error.
