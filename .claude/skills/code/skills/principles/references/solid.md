# SOLID on the rover

| Principle | On the rover | Example |
|---|---|---|
| Single responsibility | one reason to change for each class: protocol, control and logging change separately | health tracking and CSV logging are separate classes |
| Open/closed | a new variant is a new class plus one table entry | a new motor type is a driver class and one table line |
| Liskov substitution | implementations honour one contract and can share its tests, real and fake alike | every motor driver takes effort -1 to 1 |
| Interface segregation | give a user the half it needs | a command node uses the motor's write interface alone |
| Dependency inversion | pass collaborators into the constructor | a battery monitor takes its voltage reader |

## Composition, interfaces and inheritance

- A class receives its collaborators and composes them.
- Write a small interface when there is a second implementation or a test needs a fake. It is a `Protocol` or ABC
  in Python, an abstract class in C++ and an `interface` in C#. An ABC suits implementations that share code.
- Inherit for a true "is a" and for framework base classes: `Node`, `LifecycleNode`, `MonoBehaviour`.

## Decoupling by callbacks and data

- A part reports what happens through a callback and its counters through a snapshot value. The `rover_can_bus` driver
  posts events to an `EventHandler` (`DriverEvents`) and hands out a `DriverStats` snapshot, so it knows no logger,
  topic or message.
- A part that only reads takes a `const` view or a callback in place of the node.
- The node is the only class that knows ROS endpoints.
- One shared helper stands in for copies: `ParameterReader` serves the driver, the manager and the supervisor.
  Helpers that several features use sit in `common/`.

## When to hold back

- A single implementation that tests can use directly: call the concrete class.
- Add a parameter, hook or base class when a present need calls for it.
- Reuse whole parts by composing them. A few lines can run a command node and a feedback node in one process.
