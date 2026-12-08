# Object-oriented design

**Everything is class based**: logic, every ROS 2 node (publisher, subscriber, service, action, lifecycle,
component), a launch file's logic, device drivers, tools and firmware. C firmware uses the
[struct form](#c-firmware). [SOLID](solid.md) shapes how the classes fit together.

This holds for new and changed code. Converting other existing code is its own task, planned with
[plan:work](../../../../plan/skills/work/SKILL.md): report what you see.

## Shells

Where a tool requires a function, that function is a thin shell: it creates or finds an object and calls it. The
decisions, loops and error handling are in the object.

| Shell | Calls |
|---|---|
| `main()` | the object that runs the program |
| `generate_launch_description`, `generate_test_description` | the launch class |
| `OpaqueFunction` target | the launch class: pass a bound method |
| test function, fixture | the object under test |
| Arduino `setup` and `loop`, `app_main` | the application object |
| interrupt or signal handler, C callback | the object it finds, by pointer or fixed instance |

```python
def main():
    NodeProcess(BatteryMonitorNode).run()


def generate_launch_description():
    return BatteryLaunch().description()
```

```cpp
extern "C" void on_frame(void * context)  // registered with a C library
{
  static_cast<FrameCounter *>(context)->count();
}
```

The node references hold the classes behind the
[Python shells](../../../../ros2/skills/nodes/references/python-node.md) and the
[launch shell](../../../../ros2/skills/nodes/references/launch.md).

## Data

- Data that a dataclass can hold goes in one: settings, readings, results, values that travel together.
- It is `frozen=True`, and a change makes a copy with `dataclasses.replace`. Leave it mutable where its state
  really changes during its life.
- `__post_init__` checks the values, so every instance and every copy is valid.
- Plain logic takes its settings as a frozen dataclass whose every field is filled from the loaded YAML
  ([one rule](../../../../../../docs/structure/parameters.md#one-rule)).
- Hold a sequence as a `tuple`: freezing stops reassignment, and a list inside would still change.

## State and properties

- Attributes are private (`_name`). Others read state through a read-only property and change it through a method
  named for what happens.
- A setter exists where a caller sets one value, and it checks that value.
- A property is cheap and free of side effects. Work that costs time or acts on something is a method.

## Size

Small classes keep the code readable. A class that grows a second subject hands it to a new class that it receives.
The [size signals](../../../../../../docs/structure/folders.md#size-signals) prompt the look.

## Python

```python
import math
from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class MotorLimit:
    """Largest effort a motor may get.

    Example:
        >>> MotorLimit(max_effort=2.0)
        Traceback (most recent call last):
        ValueError: max_effort must be above 0 and at most 1, got 2.0
    """

    max_effort: float  # above 0, at most 1

    def __post_init__(self):
        if not 0.0 < self.max_effort <= 1.0:
            raise ValueError(f"max_effort must be above 0 and at most 1, got {self.max_effort}")


class MotorLink(Protocol):
    """What a motor needs from its device, real or fake."""

    def send(self, effort: float) -> None: ...


class Motor:
    """One motor: clamps each effort to its limit and sends it.

    Example:
        >>> class FakeLink:
        ...     def send(self, effort):
        ...         print("sent", effort)
        >>> motor = Motor(FakeLink(), MotorLimit(max_effort=0.5))
        >>> motor.drive(0.9)
        sent 0.5
        >>> motor.effort
        0.5
    """

    def __init__(self, link: MotorLink, limit: MotorLimit):
        self._link = link
        self._limit = limit
        self._effort = 0.0

    @property
    def effort(self) -> float:
        """Last effort sent, -1 to 1."""
        return self._effort

    def drive(self, wanted: float) -> None:
        """Send `wanted` within the limit. A value that is not finite sends 0."""
        top = self._limit.max_effort
        self._effort = min(top, max(-top, wanted)) if math.isfinite(wanted) else 0.0
        self._link.send(self._effort)
```

## C++

A `struct` holds values that vary independently, and stays `const` once built. Values with a rule are a class whose
constructor checks them.

```cpp
#include <algorithm>
#include <cmath>
#include <stdexcept>

class MotorLimit
{
public:
  explicit MotorLimit(double max_effort)
  : max_effort_(max_effort)
  {
    if (!(max_effort > 0.0 && max_effort <= 1.0)) {
      throw std::invalid_argument("max_effort must be above 0 and at most 1");
    }
  }
  double max_effort() const {return max_effort_;}

private:
  double max_effort_;
};

class MotorLink
{
public:
  virtual ~MotorLink() = default;
  virtual void send(double effort) = 0;
};

class Motor
{
public:
  Motor(MotorLink & link, MotorLimit limit)
  : link_(link), limit_(limit) {}

  double effort() const {return effort_;}

  void drive(double wanted)  // a value that is not finite sends 0
  {
    const double top = limit_.max_effort();
    effort_ = std::isfinite(wanted) ? std::clamp(wanted, -top, top) : 0.0;
    link_.send(effort_);
  }

private:
  MotorLink & link_;
  const MotorLimit limit_;
  double effort_{0.0};
};
```

## C#

- Value data is a `record`, and `with` makes the changed copy. State is read through get-only properties.
- The Unity project compiles C# 9. A `readonly struct` with get-only properties works there as it is.
- A `record` in Unity needs `System.Runtime.CompilerServices.IsExternalInit` declared in the project, and
  `record struct` needs C# 10.
- Values come from [YAML settings](../../../../sim/skills/unity/references/scripts.md#settings-from-yaml) into a read-only
  type. `[SerializeField]` holds references. Unity's serializer skips records.

## C firmware

A struct plus the functions that take it first plays the class role.

```c
typedef struct {
  float max_effort; /* above 0, at most 1 */
  float effort;     /* last applied, -1 to 1 */
} motor_t;

bool motor_init(motor_t *motor, float max_effort); /* false: value refused */
void motor_drive(motor_t *motor, float wanted);
float motor_effort(const motor_t *motor);
```

- Only the struct's own functions touch its fields. Readers take a `const` pointer, and fixed settings are `const`.
- A collaborator comes in as a pointer, with function pointers where a host test passes a fake.
- Interrupt handlers and HAL callbacks stay plain functions that pass the event to the struct.
- Moving a CubeMX project to C++ changes its build: ask the person first.

C++ sources, such as ESP32 sketches, follow the C++ rules.

## Sources

- [Python dataclasses](https://docs.python.org/3/library/dataclasses.html)
- [C++ Core Guidelines C.2](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines#Rc-struct)
- [Unity C# compiler](https://docs.unity3d.com/6000.0/Documentation/Manual/csharp-compiler.html)
