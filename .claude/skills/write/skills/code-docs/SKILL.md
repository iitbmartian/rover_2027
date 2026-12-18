---
name: code-docs
description: >-
  Writes docstrings, Doxygen, XML doc comments and config or interface comments. Use to "document this", or when
  adding or changing code, launch, YAML or msg files.
---

# Code documentation for rover_2027

This sets what each code element says, in which native format, and how its examples stay true. The
[write:content](../content/SKILL.md) skill sets the wording.
Names, function shape and file order: [code:principles](../../../code/skills/principles/SKILL.md#readability).

## Steps

1. Load `write:content`.
2. Read the one reference that matches the file in hand.

   | File | Reference |
   |---|---|
   | `*.launch.py` | [references/launch.md](references/launch.md) |
   | other `*.py`, and Python scripts named with a bare word | [references/python.md](references/python.md) |
   | `*.hpp`, `*.cpp` under `src/` | [references/cpp.md](references/cpp.md) |
   | `*.cs` | [references/csharp.md](references/csharp.md) |
   | anything under `firmware/` | [references/embedded.md](references/embedded.md) |
   | `*.yaml`, `*.msg`, `*.srv`, `*.action` | [references/config.md](references/config.md) |

3. Read the code you describe. Take names, units, signs and failure behaviour from it.
4. Write the comments. A changed signature, constructor or behaviour updates its docstring and example in the
   same change.
5. Prove each example as the reference describes, then run the checks below.

## Main files

A file is **main** when at least one line applies.

1. **Entry.** A program starts there: the module behind an installed script or `console_scripts`, a node,
   component or plugin source, a tool run by hand, a firmware `main`, `app_main` or `.ino` file.
2. **Launch.** It is a `*.launch.py`.
3. **Shared.** Run-time code or a launch file of another package imports or includes it. For firmware, another
   board project includes it, or it is the board's settings header.

A main file gets a file header: role, what it needs, the run command for an entry, and conventions shared by its
contents. In other files each fact sits on its class or function. Tests, `__init__.py`, `setup.py` and few-line
script shims count as other files, and a shim passes the main role to the module it calls. Imports from tests and
developer tools leave rule 3 unchanged. A test file may open with one line saying what the suite proves.

## Depth

| Element | Says | Length |
|---|---|---|
| Main file header | role, needs, run command, shared conventions | 1 to 15 lines |
| Class or struct | what an instance is; state, units, threads, failure behaviour; example | 1 to 6 lines, plus 3 to 12 of example |
| Function, method | action or result; units, frame, sign; failure result | 1 line, up to 5, plus sections |
| Property, constant, field | meaning and unit | 1 line |
| Enum | what it selects, then a comment on each value that its name leaves open | 1 line each |
| Node class | role, safety behaviour, owned state | as a class |
| Inline comment | reason, unit, sign or hazard | 1 line, up to 3 |

Topic names are listed in `contract.yaml`, and names and values are set in the YAML files. `contract.yaml` stays general:
one entry with `*` for every board, bus, wheel or computer, and notes that hold only what the name leaves open. A node's docs name a
topic only to explain behaviour.

Add a parameters section, covering all parameters, when units or ranges overflow the summary sentence. Add a
returns section when the summary leaves the result open, and an errors section for errors a caller can trigger.
Types live in the signature.

## Examples

Every public class has an example that creates an instance and uses it. This includes plain data classes. A class
that only carries a result points to the example of what produces it. Private classes and test classes are
exempt. A node class registered as a component counts as public, even when its `.cpp` declares it. A launch file's
class takes the header's `ros2 launch` lines as its example.

## Which functions

| Case | Docstring |
|---|---|
| Public function or method, ROS callbacks included | at least one line, adding a unit, result or side effect to the name |
| `main()` | one line naming the command it serves |
| Private helper | when the name leaves the contract open |
| Override | inherited: mark it `@override`, `override` or `<inheritdoc/>`, and write only what differs |
| Special method (`__init__`, `__len__`, operators) | optional; constructor parameters go here when they need a section |
| Test function | the [name](../../../test/skills/write/references/naming.md) is the sentence |
| Unity message such as `FixedUpdate` | one line when it adds a fact |

ruff is the Python style gate, set in `ruff.toml`.

## Comment content

A code comment says what the code does, and only that. A remark about what the code leaves out or is free of
(`// No ROS.`, `// no node, no spinning`, `// Plain data, the checks are in X`) adds nothing: the includes and the
class show it. Existing comments stay as they are. This applies to comments you write or change.

## Package README

A package README guides use, and a page under `docs/` explains the theory and design in depth, step by step. Each
links to the other and neither repeats the other. The README template is in
[references/readme.md](references/readme.md).

## Existing code

Bring a file up to these rules when you touch it, for the elements you change and their class. When a non-main
file you are editing has a file header, move its facts to the class or function they describe. Keep every unit,
hazard and reason.

## Checks

```bash
rover test lint                                                # ruff, hooks and repository rules
rover test <package>                                           # example tests run with the package
python3 .claude/skills/write/skills/content/scripts/prose_check.py      # lines added since HEAD
```

These cover style, tests and wording. Check the rest by reading the diff:

1. Each main file you touched has a header.
2. Each public class you touched has an example, and it is proven as its reference describes.
3. Each `ros2 run` and `ros2 launch` line names a target that exists.

`prose_check.py` counts example lines in its docstring length lead. Judge the length of the prose part.
