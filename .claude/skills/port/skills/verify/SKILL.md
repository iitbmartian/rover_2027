---
name: verify
description: >-
  Signs off a ported package: old against new, launch, leaks, hardware gaps. Use for "is the port done". Other
  changes: execute:verify. Opening the PR: git:pull-request.
argument-hint: "[package]"
---

# Verify a port

Each line of the result names the command run and what it returned. A check left out is "not run", with the
reason. Use simulation, fakes and recorded bags; hardware runs belong to a person. Put a time limit on long runs
and stop every process you start.

## Checks

Run [execute:verify](../../../execute/skills/verify/SKILL.md) first. It works from Windows too, where the script and
launch steps below are listed as not run unless run in its container.

On Ubuntu with ROS 2 Jazzy, from the repository root ([Commands on Windows](../../../repo/skills/start/references/windows.md)):

```bash
bash .claude/skills/port/skills/verify/scripts/verify_package.sh <package>
bash .claude/skills/port/skills/verify/scripts/verify_package.sh --dry-run <package>   # commands only
```

It runs `./rover check`, `./rover build` and `./rover test` for the package and its dependents, and fails when
the package ran zero passing tests. Rerun a failing command by hand for the full output.

Fix a failing check in the code, or correct a wrong test and state why. Stop at the
[loop limit](../../../repo/skills/start/references/loop.md#limit). Report a failure that predates the port with its evidence, and leave its fix to its own change.

With only the template test, the logic is untested: go back to
[code:characterize](../../../code/skills/characterize/SKILL.md).

## Compare

For each recording in `../porting/<package>/golden/`, run `golden.py check` against the new module
([code:characterize](../../../code/skills/characterize/SKILL.md)). Every difference is an intended change with its
plan or bug ID, or a mistake to fix. The gate is zero unexplained differences.

## Run it

1. Launch headless in the background: `timeout 30 ros2 launch <package> <file>`.
2. Check `ros2 node list`, `ros2 topic info -v <topic>` against `contract.yaml`, `ros2 param list`, and the log
   for unexpected warnings and errors. Send a fake input and read an output where that is cheap.
3. Stop everything and confirm with `pgrep -fa ros2`.
4. For simulation and autonomy packages, run `./rover test --layer sim <package>` where a sim test exists, with a
   time limit and a stated pass criterion. Without a GPU or display it is "not run".

## Leaks

Search `src`, `docs`, every other changed file and the new commit messages, and fix each hit:

| Look for | How |
|---|---|
| old source names | `grep -rIiE "<names of the folders in ../sources>" src docs` |
| tool or author credit | `co-authored-by`, `generated with`, session links, assistant product and vendor names |
| secrets and device values | passwords, SSIDs, IP addresses, home paths, `/dev/` names outside parameters |
| junk | `.pyc`, build output, logs, files over 2 MB outside Git LFS |

## Result

1. List open plan items and everything only the rover or real sensors can show. The hardware list also goes in
   the package README.
2. Write `../porting/<package>/verify.md`: package, repository commit, source commit, date, each check with
   command and result, comparison, launch and sim results, leak results, open items, untested on hardware.
3. Fill the Result section of `docs/porting/<package>.md`, without source names or commit ids.
4. Report in a few lines: pass or fail, what was not run, open items. Name CI jobs that only a push can show.

A passing port goes to [execute:review](../../../execute/skills/review/SKILL.md). The person asks for each commit and push.
