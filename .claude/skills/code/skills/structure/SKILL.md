---
name: structure
description: >-
  Places code in feature folders. Use before creating, moving, splitting or renaming a file or folder, when a
  file or folder grows large, or for "where does this go".
---

# Code structure for rover_2027

The goal is a tree that works as an index: a newcomer reads folder and file names and opens the right file.

The rules are in [docs/structure/folders.md](../../../../../docs/structure/folders.md). Read it first. Group and
package are chosen by [layout.md](../../../../../docs/structure/layout.md).
[code:principles](../../../code/skills/principles/SKILL.md) covers what goes inside a file.
Choose file and folder names with [naming](../../../write/skills/content/references/naming.md).

## Place new code

1. Say what a person would search for, in the rover's words. That is the feature name.
2. Look for the feature's folder in the package, starting at the README's "Where things are" table.
3. Put the node and its logic there. Code with several users goes to their closest common parent.
4. Read the new path aloud, from package to file. Each part narrows the search.
5. Update the "Where things are" table.

When a `docs/structure` rule fits the case poorly, ask the person before departing from it.

Read the reference for the files in hand.

| Files | Reference |
|---|---|
| Python, launch | [references/python.md](references/python.md) |
| C++ | [references/cpp.md](references/cpp.md) |
| C# in Unity | [references/unity.md](references/unity.md) |
| anything under `firmware/` | [references/firmware.md](references/firmware.md) |
| any move or rename of an existing file | [references/moving.md](references/moving.md) |

## Thin nodes

Follow the thin node rule in [nodes.md](../../../../../docs/structure/nodes.md#what-goes-where).

## Restructure existing code

Treat it as its own task, planned with `plan:work`. Inside a feature or fix, place the new code well and leave
the other files where they are.

## Check

```bash
python3 .claude/skills/code/skills/structure/scripts/shape_check.py                    # changed and new files
python3 .claude/skills/code/skills/structure/scripts/shape_check.py src/<group>/<package>
python3 .claude/skills/code/skills/structure/scripts/shape_check.py --all              # src and firmware
```

Each line is a lead. Split or nest what your change added, or give one line on why it stays. Report older leads
to the person.

Then read the tree once as a newcomer: from the package README, reach the file for a task in two steps. Names
and findability are judged by this reading.
