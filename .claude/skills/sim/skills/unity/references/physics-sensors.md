# Physics and sensors

## Settings

The step and solver defaults are in `ProjectSettings/TimeManager.asset` and `DynamicsManager.asset`. Scripts may
override them at Play (`Time.fixedDeltaTime`, `Physics.defaultSolverIterations`), so read both. State the step a
result was measured at.

## Articulations

`ArticulationBody` builds a robot as a tree in reduced coordinates: joints hold their locked axes exactly, which
suits long chains. The tree has one root and open chains only. Close a mechanical loop (a differential, a
four-bar linkage) with a coupling script or a regular joint.

| Value | Unit |
|---|---|
| `jointPosition`, `jointVelocity` of a revolute joint | rad, rad/s |
| `xDrive.target`, `targetVelocity`, limits | degrees, degrees/s |
| `jointForce` of a revolute joint | N m |

```csharp
ArticulationDrive drive = joint.xDrive;   // a struct: copy, change, assign back
drive.target = angleRad * Mathf.Rad2Deg;
joint.xDrive = drive;
```

- A revolute joint moves about the X axis of its anchor. Derive each joint's sign from that axis once and keep
  it in one table.
- Position control uses `stiffness` and `damping`. Velocity control uses `stiffness = 0` and `damping`. Torque
  control uses `jointForce`, with `forceLimit` bounding the drive.
- Set solver iterations on the root body for the whole articulation.
- Jitter or explosion: check masses and inertias, then the step, then iterations, then drive gains. The
  Temporal Gauss-Seidel solver type is a project-wide option for stiff chains.
- Collider shape matters for wheels: a convex mesh is a polygon and vibrates at its facet rate.

The URDF Importer creates the articulation from a URDF. Re-importing replaces hand edits, so apply tuning from a
script or an editor build step. Keep the URDF source and the ROS robot description consistent.

## Sensors

Match each sensor to the real or reference one and write the gaps in the README. Compare topic, message type and
`frame_id`. Compare rate, range, mount pose, noise, bias and stamp clock.

| Sensor | Method |
|---|---|
| joint encoders | `jointPosition`, `jointVelocity` in `FixedUpdate` |
| IMU | body velocity at the mount point, differenced over the physics time step, minus gravity: `+9.81` on z at rest |
| camera | render to a `RenderTexture`, read back, flip rows, cap the rate |
| depth | linear metres in a float texture (`32FC1`), with the far plane and out-of-range value stated |
| camera info | intrinsics from the same camera and size as the image |
| lidar, range | `Physics.Raycast`, or `RaycastCommand` for many rays |
| ground truth | its own topic, kept out of estimator inputs |

- `ReadPixels` stalls until the GPU finishes. `AsyncGPUReadback` avoids the stall and returns a few frames later,
  so stamp with the time of the request.
- Under a scriptable render pipeline, give the camera a target texture and let the pipeline render it.
- Seed noise generators, so a run repeats.
- Raw images are large (width x height x 3 x rate bytes per second). Lower rate or size before the link chokes.

## Sources

- [Physics articulations](https://docs.unity3d.com/6000.1/Documentation/Manual/physics-articulations.html)
- [ArticulationDrive](https://docs.unity3d.com/6000.1/Documentation/ScriptReference/ArticulationDrive.html)
- [AsyncGPUReadback](https://docs.unity3d.com/6000.1/Documentation/ScriptReference/Rendering.AsyncGPUReadback.html)
