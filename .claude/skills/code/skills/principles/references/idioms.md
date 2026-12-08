# Idioms

Classes, dataclasses and properties: [oop.md](oop.md).
Comment and docstring format: [write:code-docs](../../../../write/skills/code-docs/SKILL.md).

## Python

- Pass time and input into logic, so a test sets them. `latch.update(volts, now)` does this.
- Raise `ValueError` naming the parameter and the value for a bad setting.
- `ruff` limits complexity to 12 and statements to 60.

## C++

- `std::optional` for "refused or absent". A command builder returns one for a command it refuses.
- `std::unique_ptr` for ownership, a reference for a borrowed collaborator.
- `const` on values and methods that leave state alone. Names of values carry units.

## C# and Unity

- Maths in a plain class. The MonoBehaviour reads Unity and calls it.
- Values come from YAML settings, with the unit in the name.

## Firmware

- Logic takes bytes and times as arguments and returns results. Hardware calls stay in the driver.
- Fixed-size buffers, checked lengths, values from the
  [configuration header](../../structure/references/firmware.md#configuration), named with units.
