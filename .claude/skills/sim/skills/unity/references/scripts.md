# Scripts

## Lifecycle

| Message | Runs | Put there |
|---|---|---|
| `Awake` | once, when the object loads | own references, settings other scripts read |
| `OnEnable` | each time it is enabled | event subscriptions |
| `Start` | once, before the first frame update | work that needs other objects ready |
| `FixedUpdate` | each physics step | forces, joint drives, control loops, physics sensors |
| `Update` | each rendered frame | input, display, camera capture |
| `LateUpdate` | after every `Update` | followers such as a chase camera |
| `OnDisable`, `OnDestroy` | on disable or destroy | unsubscribe, zero actuators, free textures |

The order of one message across different objects is open. Make a dependency explicit with a method call, or set
it under Project Settings, Script Execution Order.

`[RuntimeInitializeOnLoadMethod]` runs a static method at Play, which can attach a component with the scene file
untouched. Such a component is invisible in edit mode, so name it in the README.

## Update and FixedUpdate

`FixedUpdate` runs zero or more times per frame, in step with physics time. At a low frame rate it comes in bursts.

- Control and force code goes in `FixedUpdate` and uses `Time.fixedDeltaTime`.
- Read key presses (`GetKeyDown`) in `Update` and hand the result to `FixedUpdate` in a field.
- Time a command timeout on real time (`Time.realtimeSinceStartup`) when it guards a link, and on physics time
  when it belongs to the control law.

## Settings from YAML

Every value, topic names and rates included, comes from a YAML file loaded at start
([one rule](../../../../../../docs/structure/parameters.md#one-rule)). A missing key stops Play with an error that
names the key and the file, and actuators stay still. The loader and its YAML library are unverified in Unity: ask
the person before adding the package.

## Serialized fields

Unity saves fields: public ones, or private ones with `[SerializeField]`. Properties, `static`, `readonly`,
dictionaries and nested containers stay unsaved. Serialize references to objects and assets, and read values from
the YAML settings.

- A value stored in a scene or prefab wins over the code, so a value left there hides the YAML one.
- Rename a serialized field with `[FormerlySerializedAs("oldName")]`, so stored references survive.

## ScriptableObjects

A `ScriptableObject` is an asset that holds what many objects share, such as references to meshes and materials.
`[CreateAssetMenu]` adds it to the Create menu. Treat it as read-only during Play: in the editor, a change made at
run time stays in the asset. Values that ROS owns arrive over ROS and keep their one home there.

## Plain classes

The maths, state machines and filters live in classes free of `UnityEngine`, where practical. They take time step
and inputs as arguments and return outputs.

```csharp
public sealed class RateLimiter
{
    readonly double maxRate;   // units per second
    public double Value { get; private set; }

    public RateLimiter(double maxRate) => this.maxRate = maxRate;

    public double Step(double target, double dt)
    {
        double step = maxRate * dt;
        Value += System.Math.Clamp(target - Value, -step, step);
        return Value;
    }
}
```

The MonoBehaviour builds it in `Awake`, calls `Step` from `FixedUpdate` and applies the result. This form compiles
outside the editor, so a test or a parity script can run it. Example unverified.

## Traps

- A destroyed `UnityEngine.Object` compares equal to `null` with `==`, while `?.` and `??` see a live reference.
  Use `==`.
- Cache `GetComponent` and scene searches in `Awake` or `Start`.
- Allocations in per-step code cause garbage collection pauses. Reuse arrays, except for data handed to
  `Publish` ([ros-link](ros-link.md#publish-and-subscribe)).
