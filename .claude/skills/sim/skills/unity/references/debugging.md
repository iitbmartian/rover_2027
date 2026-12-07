# Debugging

Read the first error in the Console. The editor log has the full text (**Console menu > Open Editor Log**). On the
ROS side use `ros2 topic list`, `ros2 topic hz` and the endpoint's output. ROS faults:
[ros2:debug](../../../../ros2/skills/debug/SKILL.md).

| Symptom | Check | Fix |
|---|---|---|
| HUD shows a failed connection | endpoint running, IP and port on both sides, firewall | start the endpoint first, match ROS Settings |
| Connected, topics silent | protocol in ROS Settings, publisher registered, exact topic name, `ROS_DOMAIN_ID` | set ROS2, correct the name |
| Unity connects to a stale endpoint | another process on the port | stop it, relaunch |
| Deserialisation errors, garbage values | generated class against the current `.msg` | regenerate and rebuild both sides |
| Loop oscillates only with ROS in it | frame rate, command age | run the loop in Unity, or use lockstep |
| Command before Play is lost | durability of the publisher | latch on the ROS side ([QoS](ros-link.md#qos)) |
| ROS nodes frozen | `use_sim_time`, `ros2 topic hz /clock` | publish `/clock` or use wall time |
| Messages or images "too old" | stamp clock against node clock | one timeline ([clocks](time-parity.md#clocks)) |
| Model shakes or flies apart | masses, step, iterations, gains, overlapping colliders | see [articulations](physics-sensors.md#articulations) |
| Joint moves the wrong way or 57 times too far | anchor axis, degrees against radians | fix sign or conversion in one place |
| Mirrored motion or pose in RViz | handedness conversion | [frames](ros-link.md#frames-and-units) |
| Image upside down, black or torn | row order, target texture, shared array | flip rows, assign texture, new array per message |
| Code default change is ignored | value stored in the scene or prefab | change it in the Inspector, or reset the component |
| "Missing script" on objects | `.meta` GUID, compile errors, absent package | restore the `.meta` or package |
| Mesh or texture missing | file starts `version https://git-lfs` | `git lfs pull` |
| Package fails to resolve | network, git on `PATH`, pinned commit | fix access, keep the pin |
| Component absent in edit mode | `RuntimeInitializeOnLoadMethod` | inspect it during Play |
| Low frame rate | **Window > Analysis > Profiler** | cut camera rate and resolution, per-frame allocations |
