---
name: inventory
description: >-
  Reads an old package: dependencies, topics, hardcoded values. Use for "look at" or "analyse" old code. Route a
  new request: repo:start. Write the port: port:package.
argument-hint: "[package]"
---

# Inventory an old package

The first step of [porting](../../../../../docs/porting/README.md): a factual picture of the package as it is
today. The notes go to `../porting/<package>/`, outside the repository.

## Ask first

Ask the [porting questions](../../../repo/skills/start/references/questions.md#porting) in the main conversation with
`AskUserQuestion`.

## Source rules

- Clone into `../sources/<repo>/` (`gh repo clone` or `git clone`), or `git pull` an existing clone. Another
  checkout may hold unpushed work that the team does not share.
- Write the branch and full commit id at the top of the notes. It is the only record of where the port came from.
- Source names, URLs and commit ids stay in `../porting/` and `../sources/`. The repository, its docs, comments
  and commit messages name only what it holds.
- Read the source tree and leave it as it is.

## Scan

1. Find the package: its `package.xml`, or the folder of a script-only package. Poll when several match.
2. Run the scanner (standard library only):

```bash
python3 -I .claude/skills/port/skills/inventory/scripts/scan_package.py <package_dir>
```

It lists files and junk, declared against imported dependencies, topics, services, actions, parameters, hardcoded
values, long functions, tests and entry points. Its findings are leads.

## Read

Open the entry node, launch files, config, URDF or xacro, C++ sources and everything flagged. Confirm or discard
each lead. Also find:

- first-party packages needed to build or run, and those reached only through topics
- third-party or vendored code, which belongs in `deps/`
- large binaries (meshes, images, models), which go through Git LFS
- behaviour that needs hardware or a simulator to test

## Messages

1. Collect every `.msg`, `.srv` and `.action` in the source clones, and every import of one
   (`from X.msg import ...`, `#include <X/msg/...>`), including names that no file defines.
2. List who publishes, serves and reads each one.
3. Group duplicates, near-duplicates (same meaning, other fields or names) and unused ones, with the
   field-by-field difference.
4. Write `../porting/interfaces/message_map.md`: old name, new name, change (kept, renamed, merged, split,
   dropped, newly defined), field differences, drafted text for new files, and the code to update.
5. Mark each row `clear` (same meaning) or `question` (meaning changes, a merge, a used field dropped, a missing
   type inferred). Each question gets a recommendation and an alternative, and every row is approved in the plan.

For an undefined type, collect every use before proposing fields. Creating the files follows
[ros2:interfaces](../../../ros2/skills/interfaces/SKILL.md).

## Report

Write `../porting/<package>/inventory.md`:

```markdown
# Inventory: <package>
Source: <repo>, branch <branch>, commit <full id>, scanned <date>

## What it does            3 sentences in plain words
## Interfaces              direction, name, type, notes; mark absolute and sim-only names
## Dependencies            first-party, third-party, vendored; declared against real; missing
## Parameters and config   what is in YAML, what is hardcoded
## Hardcoded values        confirmed items with file:line
## Known from the person   behaviour, bugs, tuned values, hardware, proof of sameness
## Tests                   real tests, lint boilerplate, what needs hardware
## Large files             for Git LFS or deps/
## Problems found          bugs, broken imports, missing definitions, dead code
## Proposed home           group and package name in src/, with the reason
## Questions               design level, each with a recommended answer
```

Then give in chat the file path, the three most important findings and the questions.

## Check

- Put a blocker first: a dependency that exists nowhere stops the build.
- Flag a name collision or a second copy for [port:duplication-scan](../duplication-scan/SKILL.md).
- Take counts and line numbers from the scan or an opened file. Mark the rest "not checked".
