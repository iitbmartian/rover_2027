# Idioms

Classes, dataclasses and properties: [oop.md](oop.md).
Comment and docstring format: [write:code-docs](../../../../write/skills/code-docs/SKILL.md).

## Python

- Pass time and input into logic, so a test sets them. `latch.update(volts, now)` does this.
- Raise `ValueError` naming the parameter and the value for a bad setting.
- `ruff` limits complexity to 12 and statements to 60. CI pins ruff v0.6.9: install that version locally. Pre-commit
  also checks Python scripts that have no `.py` extension, such as a script under `tools/`.

## C++

- `std::optional` for "refused or absent". A command builder returns one for a command it refuses.
- `std::unique_ptr` for ownership, a reference for a borrowed collaborator.
- `const` on values and methods that leave state alone. Names of values carry units.
- CI lint runs `ament_uncrustify` (Jazzy, `ament_code_style_0_78.cfg`) and `ament_cpplint`, and both block. Write
  code they accept the first time:
  - a global string constant is `const char kName[] = "x";`, not `const std::string`
  - a header includes what it uses (`<string>`, `<vector>`, `<map>`), and does not rely on another header for it
  - lines stay within 100 characters
  - a trailing comment follows two spaces after the code: `int count = 0;  // frames`
  - `package.xml` lists every package the code includes or finds (`dep_lint` checks it)
  - run `bash src/tests/tools/lint/report_lint.sh cpp` before a push, with the tools from the ROS 2 Jazzy image

## C# and Unity

- Maths in a plain class. The MonoBehaviour reads Unity and calls it.
- Values come from YAML settings, with the unit in the name.

## Firmware

- Logic takes bytes and times as arguments and returns results. Hardware calls stay in the driver.
- Fixed-size buffers, checked lengths, values from the
  [configuration header](../../structure/references/firmware.md#configuration), named with units.
