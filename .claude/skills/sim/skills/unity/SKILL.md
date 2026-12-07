---
name: unity
description: >-
  Works on the Unity simulation: C# scripts, ROS-TCP link, physics, sensors, sim time, scenes, .meta files and
  tests. Use when editing or debugging the Unity project or its parity with ROS.
---

# Unity simulation

## When

Use this for any change under a Unity project, or for a fault between Unity and ROS 2.

## Facts to read first

| Question | Source |
|---|---|
| editor version | `ProjectSettings/ProjectVersion.txt` |
| packages and their pins | `Packages/manifest.json` |
| scenes, topics, known differences, tools | [project README](../../../../../src/simulation/rover_unity/project/README.md) |
| ROS side, run commands, control modes | [package README](../../../../../src/simulation/rover_unity/README.md) |
| how Unity fits the drive stack, units, signs | [targets](../../../../../docs/structure/targets.md#unity) |

## Layout and opening

| Folder | Holds | In git |
|---|---|---|
| `Assets/` | scripts, scenes, prefabs, art, each with a `.meta` | yes |
| `Packages/` | `manifest.json`, `packages-lock.json` | yes |
| `ProjectSettings/` | physics, time, build and editor settings | yes |
| `Library/`, `Temp/`, `Logs/`, `UserSettings/` | editor caches | ignored |
| `Tools/` (beside `Assets/`) | scripts that run outside the editor | yes |

1. Run `git lfs install` and `git lfs pull` before the first open, so meshes and textures are real files.
2. In Unity Hub, add the folder that holds `Assets/`, with the editor version from `ProjectVersion.txt`.
3. Allow network access on the first open: Unity fetches the packages and builds `Library/`.
4. Open the scene the README names, read the Console, then press Play.

A different editor version rewrites settings and assets. Agree an upgrade with the team and make it its own change.

## Working steps

1. Read the script, the objects that use it and its README section.
2. Read the reference for the area:

| Area | Reference |
|---|---|
| C# structure, lifecycle, serialized data | [scripts](references/scripts.md) |
| ROS-TCP link, messages, QoS, frames | [ros-link](references/ros-link.md) |
| physics, articulations, sensors | [physics-sensors](references/physics-sensors.md) |
| sim time, lockstep, parity with Python | [time-parity](references/time-parity.md) |
| scenes, prefabs, `.meta`, merge, tests | [assets-testing](references/assets-testing.md) |
| something misbehaves | [debugging](references/debugging.md) |

3. Keep logic in a plain class and the MonoBehaviour thin.
4. Change scenes and prefabs in the editor. Where only text editing is possible, report the scene as unopened.

Shared rules: [folders and .meta](../../../code/skills/structure/references/unity.md),
[class design](../../../code/skills/principles/references/oop.md),
[C# doc comments](../../../write/skills/code-docs/references/csharp.md).

## Check

| Change | Run |
|---|---|
| any C# | editor compiles with a clean Console |
| logic copied from Python, or its settings | the parity tool ([time-parity](references/time-parity.md#parity)) |
| ROS side or topic names | `./rover test rover_unity`, which uses a fake Unity |
| scene, prefab, physics | open the scene, press Play, drive, look for missing scripts |
| plain C# classes | Edit mode tests ([assets-testing](references/assets-testing.md#tests)) |

Report what ran. Label everything that needs the editor and stayed unrun as "unverified in Unity". A test against
a fake Unity proves the ROS side only.
