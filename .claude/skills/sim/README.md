# sim skills

The Unity simulation and its ROS 2 link.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [sim:unity](#simunity) | [SKILL.md](skills/unity/SKILL.md) |

## sim:unity

Works on the Unity project: C# scripts, the ROS-TCP link, physics, sensors, sim time, scenes and tests.

**When:** Any change under a Unity project, or a fault between Unity and ROS 2.

**Steps**

1. Read the editor version, packages and project READMEs.
2. Read the script, its users and the matching reference.
3. Keep logic in a plain class and the MonoBehaviour thin.
4. Edit scenes in the editor, and run the checks for the change.

**The person:** Opens the editor and plays the scene where that is needed; agrees editor upgrades with the team.

**Outputs:** The change, with unrun editor checks labelled "unverified in Unity".

| File | Open it |
|---|---|
| [scripts.md](skills/unity/references/scripts.md) | for C# lifecycle and serialized data |
| [ros-link.md](skills/unity/references/ros-link.md) | for the link, messages, QoS and frames |
| [physics-sensors.md](skills/unity/references/physics-sensors.md) | for physics, articulations and sensors |
| [time-parity.md](skills/unity/references/time-parity.md) | for sim time, lockstep and parity with Python |
| [assets-testing.md](skills/unity/references/assets-testing.md) | for scenes, `.meta` files, merges and tests |
| [debugging.md](skills/unity/references/debugging.md) | when something misbehaves |
