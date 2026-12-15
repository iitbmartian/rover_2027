---
name: principles
description: >-
  Object-oriented, readable, copy-free code: SOLID, dataclasses, short methods, reuse. Use when planning,
  writing, fixing or refactoring code, or to remove duplication.
---

# Code principles for rover_2027

Write for a newcomer who has to read the code and change it safely.
[code:structure](../../../code/skills/structure/SKILL.md) says where files go.

## Object-oriented design

**Everything here is object-oriented**: logic, ROS 2 nodes, launch logic, device drivers, tools and firmware.
Data sits in frozen dataclasses, state behind read-only properties, and SOLID shapes how the small classes fit
together. A function that a tool requires is a thin shell that creates or finds an object and calls it. C firmware
uses a struct with its functions.

| For | Read |
|---|---|
| classes, shells, data, properties, and each language | [references/oop.md](references/oop.md) |
| responsibilities, collaborators, interfaces, inheritance | [references/solid.md](references/solid.md) |

## Before writing

1. Search for code that already does the job ([Reuse](#reuse)).
2. Read [references/oop.md](references/oop.md), and [references/idioms.md](references/idioms.md) for the language.
3. For a new class or interface, read [references/solid.md](references/solid.md).

## Readability

- **Names** use the team's domain words: [naming](../../../write/skills/content/references/naming.md).
- **One job and one level of detail** in each method: guard clauses first, at most 2 nested levels, and a second
  look past 40 lines. A setup method that checks limits, hysteresis and joints holds three candidates for named
  methods.
- **Top down** in a file: purpose, constants, data classes, main class (`__init__`, callbacks in data order, each
  private method after its caller), `main` last. Code about another subject gets its own class and module.
  Message and time conversion at the top of a node file is such a subject.
- **Plain control flow** and visible tables, such as one table of targets in a launch file.
- **Newcomer test:** from the package README, a reader reaches the right file in two steps and follows it by its
  names.

## Testable

Write the test first ([test:write](../../../test/skills/write/SKILL.md)). Logic sits in plain classes that take
their collaborators and the time as arguments. Every mock and fake lives under `src/tests/`.

## Values

Data values and their starting settings live in YAML:
[one rule](../../../../../docs/structure/parameters.md#one-rule).

Logic takes every value as class or function parameters, and the node exposes each one as a ROS parameter that
can change while it runs, live or restart, checked before it is set (`LiveParameters` in `rover_can_bus`:
[live parameters](../../../../../docs/structure/live-parameters.md#live-parameters)).

A hardware or library package holds no node, bus, board, topic or service name and no tuning number. Every value is
in `configs/` YAML and declared type-only, and an unset one is refused with its parameter and file named
(`ParameterReader` in `rover_can_bus`: [generic package](../../../../../docs/structure/live-parameters.md#generic-package)).

## Reuse

Search before naming anything new: the package, its group, the
[shared packages](../../../../../docs/structure/layout.md#which-group), the
[homes of shared values](../../../../../docs/structure/parameters.md#where-the-shared-values-live) and, for bus
frames, the [CAN codec](../../../../../src/hardware/can_bus/rover_can_bus/README.md). Search by behaviour as well
as by name: the unit, the message type, the formula.

Merge copies that **must change together**, meaning one reason would edit all of them.

| Copies of | Merge at |
|---|---|
| safety behaviour: stop, guard, limit logic | the second copy |
| other logic | the third copy |

- Two motor nodes that set up the same guard and stop are such copies: a safety fix has to reach both.
- An identical `positive()` check in a driver node and a sensor node is a copy too.
- Code that looks alike but changes for different reasons stays separate.
- A shared class or method that grows mode flags goes back to separate copies.
- Across packages, `docs/structure` is stricter: code and data
  [two groups need](../../../../../docs/structure/layout.md#which-group), and a helper a
  [second package needs](../../../../../docs/structure/parameters.md#files), move to `src/common` or `src/interfaces`.
- Within a package, shared code goes in the closest common parent
  ([folders.md](../../../../../docs/structure/folders.md#feature-folders)).

## One source, no leftovers

- Each name, value and rule has one source. A second copy that must be kept equal is a bug waiting.
- No wrapper around a wrapper, no class that only forwards, no shim that keeps an old name alive.
- Remove, do not deprecate: when a message, parameter, file or function is replaced, delete the old one and change every
  user in the same change. A deprecated leftover stays for ever.

## Only what is needed

For everything a change adds, ask what breaks or who gets lost without it.

- Remove dead and commented-out code, unused imports, files and configuration keys, and generated output that a
  command rebuilds.
- Guard the cases that can happen. [solid.md](references/solid.md#when-to-hold-back) says when an interface or
  base class earns its place.
- Keep every working feature, mode, node and tool. Removing one is the person's decision, asked by name.

## Splitting

- A split pays when each part reads on its own. Steps that share state throughout stay together in one class.
- Record behaviour before a refactor that could change how the rover moves
  ([code:characterize](../characterize/SKILL.md)).

## Check

Run both scripts on the packages you touched:

```bash
python3 .claude/skills/code/skills/principles/scripts/find_duplicates.py src/<group>/<package>
python3 .claude/skills/code/skills/structure/scripts/shape_check.py src/<group>/<package>
```

Read both sides of a match before calling it a copy. Merge or split what your change added, and give one line on
why each remaining lead in your lines stays. Report older leads to the person. `ruff`, `ruff format` and the repository rules
(`rover test lint`) are the gates. Then apply the newcomer test.
