---
name: duplication-scan
description: >-
  Finds copies across old sources and the monorepo. Use before porting packages that share code, and for
  "duplicates", "two versions of" or merging packages.
---

# Duplication scan

Two copies of one job drift apart, so each gets a decision before the port. The merge rules are in
[code:principles](../../../code/skills/principles/SKILL.md#reuse). The scan finds leads, and reading both sides
settles them.

## Scope

Start with the group being ported: one package against the rest, a whole group, or old sources against `src`.
Old sources are the fresh clones under `../sources/` ([port:inventory](../inventory/SKILL.md#source-rules)).

## Run

```bash
python3 -I .claude/skills/code/skills/principles/scripts/find_duplicates.py <dir> [<dir> ...]
```

It reports identical files, same-name near copies and repeated blocks
([script](../../../code/skills/principles/scripts/find_duplicates.py)). `--min-lines 6` finds more,
`--ext py,cpp,yaml` narrows, `--similar 0.7` loosens name matches.

## Classify

Read both sides of each finding and class it by [references/classes.md](references/classes.md). A finding read on
one side only is "unconfirmed". The scan compares text, so also skim files with similar roles, such as
controllers and CAN helpers.

## Ask

Each extraction goes into the port plan for approval.

| Recommend as decided | Put as a question |
|---|---|
| exact copies, junk, repeated constants, copies that differ only in values | copies that behave differently; a change to a package boundary, message or topic; anything that changes how the rover moves |

Before choosing between two copies that behave differently, show the difference in a few lines, then recommend.

## Report

Write `../porting/<package or group>/duplication.md`: scope and commands, noise dropped, one row per real finding
(locations, class, evidence, decision or question, effect on the layout), then the extractions the port performs.
Give in chat the number of real findings, what is decided and what needs an answer.
