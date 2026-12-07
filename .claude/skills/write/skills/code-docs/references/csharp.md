# C#

XML documentation comments.

## Format

| Part | Form |
|---|---|
| Summary | `/// <summary>One sentence.</summary>` |
| Detail | `<remarks>` |
| Parameters, result | `<param name="dt">`, `<returns>` |
| Errors | `<exception cref="...">` |
| Example | `<example><code>` |
| Reference | `<paramref name="..."/>`, `<see cref="..."/>` |
| Override, interface member | `/// <inheritdoc/>` |

Wrap code that holds `<` or `&` in `<![CDATA[ ... ]]>`. Doc comments attach to types and members, so a file's
header is the summary of its main type. A comment above `namespace` belongs on that type. Inspector fields explain
themselves to the person in the editor with `[Tooltip("... with unit")]`, which serves as their documentation.

## Plain class

For a class that models a pack:

```csharp
/// <summary>Charge left in a simulated pack.</summary>
/// <example><code>
/// var pack = new Power.Battery(new Power.BatterySpec(capacity: 10.0));
/// double left = pack.Drain(current: 2.0, dt: 3600.0);  // 8.0
/// </code></example>
public class Battery
{
    /// <summary>Draws <paramref name="current"/> amperes for <paramref name="dt"/> seconds.</summary>
    /// <returns>Charge left in Ah, at least 0.</returns>
    public double Drain(double current, double dt)
```

A data type such as `BatterySpec` shows `new` with its arguments, then the call that takes it.

## Components

Unity creates a `MonoBehaviour` with `AddComponent`, so the example does too:

```csharp
/// <example><code><![CDATA[
/// var gauge = rover.AddComponent<BatteryGauge>();
/// gauge.Capacity = 10.0f;    // Ah, the setter refuses 0 and below
/// gauge.Refill();            // start from a full pack
/// ]]></code></example>
```

Here `rover` is the `GameObject`. Name such givens in a comment when their names leave them open.

## Prove the examples

An example is proven by compiling the same lines against the source.

| Code | How |
|---|---|
| Free of `UnityEngine` | put the lines in a `Main` in a temporary folder outside the repository, compile it with the source file, run it and compare the value |
| Uses `UnityEngine` | paste the lines into a temporary script in the project, let the editor compile, check the Console, then delete the script |

`build_and_run` in `src/simulation/rover_unity/project/Tools/Parity/parity.py` shows how to call the compiler and
runtime bundled with the Unity editor. Where C# code copies Python code, as the
[Unity wheel loops](../../../../../../docs/structure/targets.md#unity) do, also run `parity.py` after a change to
either side.

Compiling needs a machine with the Unity editor. On other machines, check names and signatures against the source and
write "example unverified" in the pull request.
