---
name: package
description: >-
  Writes the approved port: "build the ported package", "migrate it per the plan". First stop for "port X":
  repo:start. Reading the old code: port:inventory.
argument-hint: "[package]"
---

# Port a package

The phases and the plan template are in [docs/porting](../../../../../docs/porting/README.md). The result does
what the old package did, with the approved changes, and follows
[CONTRIBUTING.md](../../../../../CONTRIBUTING.md). Where restructuring and behaviour conflict, keep the behaviour
and take the point back to the plan.

## Ask first

Ask the [porting questions](../../../repo/skills/start/references/questions.md#porting) in the main conversation with
`AskUserQuestion`. For a topic the inventory or plan already
answers, quote the answer and ask the person to confirm it.

## Approval

Read `docs/porting/<package>.md`. When it is missing or unapproved, run the analysis, plan with
[plan:work](../../../plan/skills/work/SKILL.md) and wait. "Approve all except S4" moves S4 to Not doing.

[execute:build](../../../execute/skills/build/SKILL.md) builds the approved plan. Its writers take Scaffold through
Contract and tests, and the lead does Record.

A change the plan leaves out gets a row marked `new`, an explanation and approval before it is built. Work that does not
depend on it continues.

Work on a branch as CONTRIBUTING.md says. The person asks for each commit and push.

## Scaffold

```bash
rover create <group> <name> --type python|library|cpp|interface --desc "<one line>"
```

For packages of mostly assets and launch files (description, worlds, bringup) use `--type cpp` and install the
extra folders in `CMakeLists.txt`. Delete the example logic and test once real ones exist.

## Move logic

Bring files over by [references/source-rules.md](references/source-rules.md). Place and shape code by
[code:structure](../../../code/skills/structure/SKILL.md) and
[code:principles](../../../code/skills/principles/SKILL.md).

- Nodes, drivers, tools and launch logic are [class based](../../../code/skills/principles/references/oop.md).
  Module functions of the source become methods.
- Computation goes in plain classes, and the node stays thin.
- Perform each extraction the plan lists, once.
- Wheel order, CAN ids and frame names come from the shared library or parameters.
- The old values move to YAML unchanged unless a plan item changes one
  ([one rule](../../../../../docs/structure/parameters.md#one-rule)).
- Nodes use [placeholder names](../../../ros2/skills/nodes/references/names.md), and launch files remap them from YAML.
- When the old package does several unrelated jobs, ask about a split.

## Contract and tests

- `contract.yaml` lists every topic, service and action with type, frame, QoS and rate, marked `active`.
- Move the characterization tests ([code:characterize](../../../code/skills/characterize/SKILL.md)) into
  `src/tests/unit/<group>/<package>/`. A port without them is for packages with no logic, and the plan says so.
- Required tests and layer markers: [Tests](../../../../../CONTRIBUTING.md#tests).
- Bring old tests that still check behaviour. Lint boilerplate stays behind.
- Measurement tools and test harnesses go in `src/tests/sim/checks`, apart from what runs on the rover.
- Apply the listed fixes with [bug:fix](../../../bug/skills/fix/SKILL.md): failing test first.

## Record

1. Write the package README from the ported code: scope, topics, parameters, run, test, untested on hardware.
2. Prove it with [port:verify](../verify/SKILL.md), then [execute:review](../../../execute/skills/review/SKILL.md).
3. Fill the plan's Result: each ID done or not, with evidence, and what is untested on hardware.
4. Mark the updated code in `../porting/interfaces/message_map.md`.
5. Report for the final review. A smaller faithful port with listed follow-ups beats a hidden redesign.

## Check

Each plan row is done or explained, each removal is named in Removed, and port:verify passes or each failing line
has a written reason.
