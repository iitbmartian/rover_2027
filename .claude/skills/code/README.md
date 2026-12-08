# code skills

Placing and writing code so that people can find it, read it and change it safely.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [code:structure](#codestructure) | [SKILL.md](skills/structure/SKILL.md) |
| [code:principles](#codeprinciples) | [SKILL.md](skills/principles/SKILL.md) |
| [code:characterize](#codecharacterize) | [SKILL.md](skills/characterize/SKILL.md) |
| [code:design-review](#codedesign-review) | [SKILL.md](skills/design-review/SKILL.md) |

## code:structure

Places code in feature folders, with a node beside its logic.

**When:** Before creating, moving, splitting or renaming a file or folder, or when one grows large.

**Steps**

1. Read [folders.md](../../../docs/structure/folders.md).
2. Name the feature in the rover's words and find its folder.
3. Place the node and its logic there; shared code goes to the closest common parent.
4. Update the "Where things are" table and run the shape check.

**The person:** Is asked before a `docs/structure` rule is departed from.

**Outputs:** A tree where a newcomer reaches the right file in two steps.

| File | Open it |
|---|---|
| [python.md](skills/structure/references/python.md) | for Python and launch files |
| [cpp.md](skills/structure/references/cpp.md) | for C++ |
| [unity.md](skills/structure/references/unity.md) | for C# in Unity |
| [firmware.md](skills/structure/references/firmware.md) | for anything under `firmware/` |
| [moving.md](skills/structure/references/moving.md) | for any move or rename of an existing file |
| [shape_check.py](skills/structure/scripts/shape_check.py) | after a change, for long files, crowded folders and deep nesting |

## code:principles

Sets object-oriented, readable, copy-free code: SOLID, frozen dataclasses, short methods and reuse.

**When:** While planning, writing, fixing or refactoring code.

**Steps**

1. Search for code that already does the job.
2. Write classes with data in frozen dataclasses and state behind read-only properties.
3. Merge copies that must change together: safety logic at the second copy, other logic at the third.
4. Remove dead code, then run both check scripts.

**The person:** Decides, by name, on removing any working feature.

**Outputs:** Short code with one home per job, and one line on each lead that stays.

| File | Open it |
|---|---|
| [oop.md](skills/principles/references/oop.md) | for classes, shells, data and properties in each language |
| [solid.md](skills/principles/references/solid.md) | for a new class, interface or base class |
| [idioms.md](skills/principles/references/idioms.md) | for the language in hand |
| [find_duplicates.py](skills/principles/scripts/find_duplicates.py) | after a code change, or to find copies across folders |

## code:characterize

Records what code computes today, before its shape changes.

**When:** Before a move, split, refactor or port.

**Steps**

1. Pick units: controllers, kinematics, filters, framing, geometry and parameter handling.
2. Record outputs over a grid of inputs from the unedited code.
3. Spot check cases by hand and write 10 to 30 permanent tests per unit.
4. After the change, run `check` and explain every difference.

**The person:** Answers questions on surprising outputs.

**Outputs:** Unit tests in `src/tests/unit/`, golden files and `characterization.md` in `../porting/<package>/`.

| File | Open it |
|---|---|
| [golden.py](skills/characterize/scripts/golden.py) | to record outputs, and to compare them after the change |

## code:design-review

Judges existing code against design and safety rules, and returns a ranked list. Code stays as it is.

**When:** "Audit this package", "is this code ok", or the review step of a port.

**Steps**

1. Set the scope: old source, a package or a diff.
2. Read the entry node, its logic, then launch and config files.
3. Record each finding with severity, rule, `path:line`, fix and handling.
4. Report the three issues that matter most, the findings and the questions.

**The person:** Answers each question and approves every change through `plan:work`.

**Outputs:** A report in chat, or `../porting/<package>/review.md`.

| File | Open it |
|---|---|
| [rules.md](skills/design-review/references/rules.md) | while reviewing, and for the severity scale that all reviews share |
