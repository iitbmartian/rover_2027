# Review rules

## Where the rules live

| Area | Rules |
|---|---|
| dependency direction, group, interfaces package | [layout.md](../../../../../../docs/structure/layout.md), enforced by `src/tests/tools/lint/dep_lint.py` |
| thin nodes, names, QoS, time, callbacks, launch wiring | [nodes.md](../../../../../../docs/structure/nodes.md), [ros2:nodes](../../../../ros2/skills/nodes/SKILL.md) |
| parameters, shared constants | [parameters.md](../../../../../../docs/structure/parameters.md) |
| contract and required tests | [CONTRIBUTING.md](../../../../../../CONTRIBUTING.md) |
| classes, dataclasses, properties | [oop.md](../../principles/references/oop.md) |
| SOLID | [solid.md](../../principles/references/solid.md) |
| readability and copies | [code:principles](../../principles/SKILL.md) |

## Object-oriented design

Judge these against [oop.md](../../principles/references/oop.md) and
[solid.md](../../principles/references/solid.md), with one finding for each module.

- A node, launch file, driver, tool or firmware module keeps logic outside a class. In C firmware, outside a
  struct and its functions.
- A function that a tool requires does more than create or find an object and call it.
- Values travel as dicts, tuples or long argument lists in place of a dataclass.
- A dataclass is mutable while its values stay fixed, or accepts a bad value.
- Code outside a class writes its attributes, or a property is costly or changes state.
- A class has two reasons to change, or builds a collaborator that its caller could pass in.
- An interface serves a single implementation that tests could use directly.
- Inheritance serves only to share code.

## Also check

- Each node module stays private to its node: shared code and constants come from a library module.
- Simulation consumes the rover stack. Estimation, mapping and navigation run without a Gazebo package.
- `__init__` returns without spinning, and shutdown is clean.
- State shared between callbacks is protected or avoided.
- Timestamps come from the node clock.
- Stamped messages set `frame_id`, and covariances hold intended values.
- Units and sign conventions are written down where a value crosses a package boundary: rad or deg, m or mm,
  ticks, direction flips.
- A message carries fields its readers use.

## Configuration, messages and architecture

- A data value in logic or ROS code, or a default for a setting
  ([one rule](../../../../../../docs/structure/parameters.md#one-rule)).
- A real topic, service or action name, a QoS setting or an Inspector value written in code or a scene, or a
  `contract.yaml` that differs from the YAML ([names](../../../../ros2/skills/nodes/references/names.md)).
- A node that starts or moves with a value unset, or an error that leaves out the parameter or the file.
- A shared value with a second home, or a config file whose name hides its subject.
- A custom message where a standard type fits, a loose array or an overloaded field
  ([ros2:interfaces](../../../../ros2/skills/interfaces/SKILL.md#choose-the-type)).
- A spare node, topic or conversion, or a large or fast chain left uncomposed
  ([nodes.md](../../../../../../docs/structure/nodes.md#one-node-or-several)).
- A board value outside the [configuration header](../../structure/references/firmware.md#configuration).

## Safety and hardware

- A command path times out to a safe state when input stops. A path without this is a finding.
- Limits (speed, steering angle, current) are enforced in one place.
- Hardware-only behaviour sits behind an interface that tests can fake.

## Code quality

- Bare `except`, swallowed errors, `print` in place of the logger, mutable default arguments.
- Dead code, commented-out blocks, unused imports and dependencies, unreachable branches.
- Logic has unit tests, nodes have at least a launch test, and tests run without hardware. Lint boilerplate alone
  leaves a package untested.
- Generated files (`.pyc`, build output, logs) stay out of the tree, and large binaries go through Git LFS.
- `package.xml` lists exactly what the code uses.

## Severity

One scale for `code:design-review`, `execute:review`, `git:review` and `firmware:review`.

| Severity | Meaning |
|---|---|
| Blocker | fails to build or fails a check, imports something missing, behaves wrongly, has an unsafe command path, or misses a plan item |
| Should fix | a correctness risk, a broken layering or design rule, a value or default in code, untested behaviour, duplicated logic |
| Nit | naming, comments, local style. Optional: mention it when cheap and clear, and leave it to the person |
