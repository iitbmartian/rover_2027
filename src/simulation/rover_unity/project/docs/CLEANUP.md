# Scene and what was removed

## Scene `mars_1`

The inactive old rover instance (prefab `urdf_full_withdifferential`) and its 8 anchor objects were removed, with
`RoverController.cs`. The prefab itself stays: `Assets/Editor/BuildCoupledRoverPrefab.cs` builds the coupled rover
from it. 17 components have a script that is not installed (the old Perception package: 16 label components and
`_PerceptionSettings`). They were there before and are left as they are; delete them in the editor when ready.
File IDs of the 17 components in `mars_1.unity` (script guid 8b33f0bc... for the 16 labels, c5ee903f... for the
settings): 102347353, 169015676, 372785295, 706669001, 711764843, 988172370, 1116041784, 1190449609,
1244891114, 1336869494, 1421591750, 1582420173, 1606206419, 1687296346, 2045405271, 2135269824, and 1265768035
(`_PerceptionSettings`).

`ProjectSettings/EditorBuildSettings.asset` lists `mars_1`. Cloud project and organisation ids were removed from
`ProjectSettings.asset`.

## What was removed (not ported)

By name, with what it did:

- Old rover import `mobility urdf adaptation/` (398 MB) and its two prefabs; older URDF rovers
  `urdf_full_4fuckthisshit*`, `urdf_full_urdf_mobility_1`; toy prefabs (capsule, cube, cylinder, sphere)
- Indoor kit `Barking_Dog/` (65 MB), second Mars terrain `mars-surface-terrain-model/` (43 MB)
- Scenes `SampleScene`, `TestScene`, `mars`, `mar2` and two scene templates; the URP template page `TutorialInfo/`
- Scripts: earlier drive and PID experiments (`RoverControl*.cs`, `RoverControllerN.cs`, `drive.cs`, `PIDcontrol.cs`,
  `PIDscript.cs`, `PidLogger.cs`), the arm keyboard control `5DOF_hand.cs`, `ArtificialDifferential.cs`,
  `suspension_stable.cs`, `wheels.cs`, `Move.cs`, `DebugVisuals.cs`, the item spawner (`item.cs`, `ItemSpawn.cs`,
  `ItemSpawner.cs`), `test_ros_script.cs`, three `.bak` copies, and `RoverController.cs`
- Backups folder (older copies of scripts), the dummy `rover_ekf` ROS package, auto-tuner code in `MobilityPid.cs`

Left out until the editor check, then delete or restore (listed here so they are not lost; none is referenced by
`mars_1` or the prefabs by GUID, but an importer may look up some by file name):

- `Assets/TextMesh Pro/` (37 files: fonts, resources, shaders, sprites; Unity offers to import it again when a
  TMP text is added)
- `Assets/martian-terrain(1)/textures/` Diffuse.png, Normal.png, roughness.png
- `Assets/martian-terrain(1)/source/Martian Terrain/` `displacement.tif`, `New Material 1.mat`, and
  `Materials/` Diffuse.mat, Normal.mat, roughness.mat

Kept although unused ("ask" files, decided): the URDF export of the rover with its STL meshes, `imu.cs`,
`WheelEncoder.cs`, `Clock.cs`, `DataLoggerVO.cs` with one recording, the other ArUco images, `Default.mat`,
`RoverLabelConfig.asset`, the ROS message generator settings.

Not ported (outside this folder): the reports and plans of the source project (`docs/`, two PDFs) and the
`Backups/x2_fix_*` copies of the external web app.
