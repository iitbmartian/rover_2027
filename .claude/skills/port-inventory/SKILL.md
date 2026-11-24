---
name: port-inventory
description: Inventory a ROS 2 source package before it is ported into the rover_2027 monorepo. Use this whenever the user says to port, bring in, import, migrate, analyze, audit or "look at" a package (for example rover_gazebo, rover_ekf, rover_slam, rover_nav2, rover_bringup, can_controller), or asks what a package depends on, which topics it uses, or what is hardcoded in it, even if they do not say "inventory". Clones the source fresh, records its commit, runs a scan, reads the code, and writes a report to the local porting folder. Read-only on the source.
---

# port-inventory

Step 1 of porting a package. The goal is a factual picture of the package as it is today, so the
later steps (duplication scan, review, port) work from evidence and not from memory.

## Ground rules

- **Fresh source.** Clone the source repo into `../sources/<repo>/` with `gh repo clone`
  (use `git pull` if it is already there). Never read it from some other checkout, because a local
  branch can hold unpushed work that is not what the team shares. If the user wants a specific branch,
  they will say so.
- **Record the commit.** Write the full SHA and branch at the top of the report. It is the only record
  of where the port came from.
- **Keep the source out of the monorepo.** Names, URLs and SHAs of the source repos go only in the
  local report under `../porting/`. Never write them into `rover_2027`, its docs,
  commit messages or comments.
- **Read-only.** Do not edit the source tree.
- No tool or author credit lines in anything you write. Prose uses commas and periods, no em dashes.

## Steps

1. **Locate** the package: find its `package.xml`, or the folder for a script-only package. If several
   candidates match the name, list them and ask which one.
2. **Scan** with the bundled script, which is standard library only:
   `python3 -I .claude/skills/port-inventory/scripts/scan_package.py <package_dir>`
   It lists files and junk, declared against imported dependencies, topics, services and actions,
   parameters with defaults, hardcoded values, long functions, tests, and entry points.
3. **Read what the script cannot see.** Open the entry point node, the launch files, config YAML,
   URDF or xacro, C++ sources and anything it flagged. Confirm or discard each flagged item, since the
   script matches patterns and is wrong sometimes. Also find:
   - which other first-party packages this one needs at build or run time, and which it only talks to
     through topics
   - third-party or vendored code it carries (copies of upstream drivers, prebuilt libraries) that
     belongs in `deps/` and not in the source tree
   - large binary assets (meshes, images, models), which go through Git LFS
   - behavior that needs hardware or a simulator to test
4. **Write the report** to `../porting/<package>/inventory.md`:

```
# Inventory: <package>
Source: <repo>, branch <b>, commit <full sha>, scanned <date>

## What it does            (3 sentences, in plain words)
## Interfaces              (table: direction, topic, type, notes; mark absolute names and sim-only ones)
## Dependencies            (first-party, third-party, vendored; declared against real; anything missing)
## Parameters and config   (what is in YAML, what is hardcoded in code)
## Hardcoded values        (confirmed items only, with file:line)
## Tests                   (what exists, what is only lint boilerplate, what needs hardware)
## Large files             (candidates for LFS or for deps/)
## Problems found          (bugs, broken imports, missing definitions, dead code)
## Proposed home           (src group and package name in rover_2027, and why)
## Questions for the maintainer       (only design level ones, with a recommended answer each)
```

5. **Report back** in a few lines: where the report is, the three most important findings, and the
   questions. Do not paste the whole report.

## Judgement calls

- A dependency that is declared but missing from every repo (a package that does not exist anywhere) is
  a blocker. Say so near the top, since the port cannot build until it is resolved.
- If the package name collides with another source package, or two copies exist, flag it here and let
  `duplication-scan` decide which one wins.
- Counts and line numbers must come from the scan or from files you opened, not from memory. If you
  could not check something, say it was not checked.
