---
name: duplication-scan
description: Find and resolve duplicated code across the source packages and the rover_2027 monorepo. Use this whenever the user mentions duplicates, copies, redundant or repeated code, "two versions of" something, merging packages, or removing duplication, and before porting any package or group of packages (simulation, autonomy, electronics) so shared logic is extracted once. Runs a bundled comparison script, filters out template boilerplate, classifies each real finding, and writes decisions to the local porting folder. Read-only, it recommends and does not delete.
---

# duplication-scan

Step 2 of porting. Duplicated code is how two fixes drift apart, so find it before porting and make a
decision for each copy. The scan finds leads. You decide what is real by reading both sides.

## Ground rules

- Source repos are cloned fresh under `../sources/` (see `port-inventory`). Compare
  those, plus `src` when part of the work is already ported.
- Reports go to `../porting/<package or group>/duplication.md`, never into
  `rover_2027`. No source repo names, URLs or SHAs in the monorepo.
- Read-only. No tool or author credit lines. Prose uses commas and periods, no em dashes.

## Steps

1. **Choose the scope.** One package against the rest, a whole group (for example everything for
   simulation and autonomy), or sources against the monorepo. A wider scope finds more but takes
   longer to triage, so start with the group being ported.
2. **Run the scan** (standard library only):
   `python3 -I .claude/skills/duplication-scan/scripts/find_duplicates.py <dir> [<dir> ...]`
   Useful flags: `--min-lines 6` for more sensitivity, `--ext py,cpp,yaml` to narrow, `--similar 0.7`
   for looser same-name matches. It reports identical files, same-name near copies, and repeated blocks.
3. **Remove template noise first.** These always match and are not real findings, because
   `.claude/tools/new_package.py` generates them: `test_copyright.py`, `test_flake8.py`, `test_pep257.py`,
   `setup.py` skeletons, `package.xml` skeletons, `setup.cfg`, `resource/` markers. Mention them in one
   line and move on.
4. **Read both sides of each remaining finding** and classify it:

| Class | What it looks like | Recommended action |
|---|---|---|
| Exact copy | identical file or block | keep one, delete the other, repoint imports |
| Diverged copy | same origin, now differs | diff them, state what differs, choose a canonical one |
| Same logic, different home | PID, CAN framing, wheel geometry written twice | extract one shared library, in `src/common` if two or more packages use it, otherwise inside the owning package |
| Copy with changed values | same structure, different constants | one implementation, constants into parameters |
| Looks alike only | similar shape, different purpose | keep, write one line on why |

5. **Recommend or ask.** Nothing is decided here, every extraction goes into the plan (`port-plan`).
   - *Clear, so recommend as decided:* exact copies, junk, repeated constants, copy with only values
     changed.
   - *Question for the plan:* diverged copies whose behavior differs (name what differs, and which side you would
     keep and why), anything that would change a package boundary, a message or a topic, and any case
     where choosing wrongly would change how the rover moves.
   Never pick a winner silently between two copies that behave differently. Show the behavioral
   difference, in a few lines, and give a recommendation.
6. **Write the report** to `duplication.md`: scope and commands run, the noise you dropped, then one
   table row per real finding (locations, class, evidence, decision or question, effect on the target
   layout). End with the list of extractions that the port step must perform.
7. **Report back** in a few lines: how many real findings, what is decided, what needs an answer.

## Judgement calls

- A match of under about 10 lines in glue code (imports, launch boilerplate, logging setup) is rarely
  worth extracting. Prefer fewer, bigger extractions to many tiny helper modules.
- Extracting is only worth it when the two sides really must change together. If they may diverge on
  purpose (two different drive modes that happen to start alike), leave them and say why.
- The scan sees text, not meaning. Two functions that do the same thing in different code will not
  match, so skim the files with similar names or roles (for example controllers and CAN helpers) even
  when the scan found nothing.
- Only claim a duplicate you have read on both sides. If you only have the scan line, say "unconfirmed".
