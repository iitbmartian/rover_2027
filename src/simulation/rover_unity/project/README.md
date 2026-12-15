# Unity project

The Unity simulation of the rover: scene `mars_1` (Mars ground, ArUco cubes, tools), the rover with its
rocker-differential coupling, camera publishers, a bridge to ROS and tools to record datasets. ROS side
(adapter, endpoint, launch): the parent package, `rover_unity`.

## Open it

1. Unity Hub, editor **6000.1.17f1** (Unity 6, URP). Add this folder as a project.
2. First open needs network and a few minutes: Unity fetches the git packages in `Packages/manifest.json`
   (ROS-TCP-Connector, URDF-Importer, both pinned) and builds `Library/` (not committed, about 1 GB).
3. Open `Assets/Scenes/mars_1.unity` (it is the only entry in the build settings), press Play.
4. `MobilityBridge` attaches itself to the rover at Play. ROS address: `Assets/Resources/ROSConnectionPrefab.prefab`.
5. Git LFS is needed for a checkout (`git lfs install`): meshes (`*.fbx`, `*.STL`) and textures
   (`*.tif`, `*.png`) of this folder are stored there. About 36 MB in total.


## Topics

| Topic | Direction | From |
|---|---|---|
| `/unity/joint_states`, `/unity/controller_state` | Unity to ROS | `MobilityBridge` |
| `/unity/effort_cmd`, `/unity/step_cmd` | ROS to Unity | effort and lockstep modes |
| `/mobility/wheel_setpoints`, `/mobility/controller_config`, `/mobility/controller_enable` | ROS to Unity | setpoint mode (C# loops) |
| `/safety/brake` | ROS to Unity | every mode |
| `/cmd_vel`, `/mobility/steer_mode` | ROS to Unity | twist mode |
| `/camera/image_raw`, `/camera/depth_image`, `/camera/camera_info` | Unity to ROS | `CameraPublisher`, `DepthPublisher`, `CameraInfoPublisher` |

The names are Inspector fields; they are absolute, so a `names:=` remap or a namespace on the ROS side needs the
fields changed too. Brake: setpoint mode zeroes the effort, twist mode sends a zero command so the servos hold
the wheels still.

Cameras follow the Gazebo bridge (`rover_gazebo/config/bridge.yaml`): same topic names, `rgb8` image and `32FC1`
depth, frame `camera_optical_frame` (`frameId` field, as `rover_description` defines it), 15 Hz.
Still different from Gazebo:

- Depth: metres come from a shader that multiplies by 1000; sky and anything beyond the far plane (1000 m) reads
  1000 m. Gazebo has a far plane of 20 m and no return beyond it.
- Stamps use Unity's own time (`Time.timeAsDouble`), not the `/clock` of lockstep mode, so images drift against
  `/clock` there. No TF is published; the optical frame comes from `rover_description`, and the Unity camera mount
  was not compared with the `camera_joint` position.
- Field of view is 60 deg vertical (about 91.5 deg horizontal), Gazebo 90 deg horizontal. Camera info is built
  from `DepthCam`; the colour camera `left_cam` has the same size (640x360) but its own field of view setting.
- No point cloud, no lidar, no IMU, no odometry in `mars_1` (`imu.cs`, `WheelEncoder.cs`, `Clock.cs` exist but are
  not on any object, kept for later; `Clock.cs` would fight the lockstep clock).
- `mars_1` has several cameras, each with an audio listener.

## PID parity

`Assets/Scripts/CoupledDiff/MobilityPid.cs` is the C# copy of the 8 wheel loops used in setpoint mode
(`rover_drive_control`: `pid.py`, `controller.py`). The auto-tuner extensions were removed. Input that is not finite
gives zero effort and resets the loop, as `pid.py` does. Check it any time either side changes:

    python3 Tools/Parity/parity.py          # UNITY_EDITOR=<editor folder> if not in ~/Unity/Hub/Editor/6000.1.17f1/Editor

It builds the C# with the compiler and .NET runtime inside the editor folder (the editor is not started) and
compares 3 x 4000 steps x 8 joints: clean, faults (NaN and infinite setpoint, measurement, rates, NaN/zero/negative
`dt`) and negative-zero setpoints. Result on the day of the port: worst difference 0 in all three, PARITY OK
(the older C# version failed the fault case, see the analysis).

## Licences (LICENSES-TODO)

Third party assets whose licence was not checked, to resolve before this repository is shared or released:

- `Assets/martian-terrain(1)/` (Mars ground mesh and textures)
- `Assets/Product_Hammers.fbx` (hammer and mallet models)
- ArUco marker images in `Assets/aruco/`
- Unity packages (URP, Input System, ROS-TCP-Connector, URDF-Importer) are fetched by Unity under their own licences
- The repository itself has no licence yet

## Tools

- `Tools/Parity/`: PID parity, above.
- `Tools/DriveCheck/`: `drive_check.py` drives the shown rover through forward, arc, reverse, crab, spot, explicit and
  brake and writes the errors. Run it headless with `-executeMethod PlayFromCommandLine.Run -rover old|v82
  -flatGround` and a launch of `mobility.launch.py domain:=unity rover_model:=<same>`.
- `Tools/RoverAcceptance/`: headless acceptance drive on flat ground in a throwaway copy (needs the editor, and
  the project opened once for `Library/PackageCache`; set `UNITY_EDITOR`).
- `Tools/Dataset/`, `inspect_dataset.py`, `Assets/SynthCapture/`: dataset capture (YOLO, trajectories) and checks.

Scene `mars_1`, what was removed from the source project and what is kept: [docs/CLEANUP.md](docs/CLEANUP.md).

Left out: the headless bridge test of the old ROS side (`MobilityBridgeTest`): it starts the old launch files and
is not self-contained. To be redone with the new `rover_unity` launch.
