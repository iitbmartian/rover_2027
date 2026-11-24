---
name: port-verify
description: Verify a package that was just ported into rover_2027 and record the result. Use this whenever the user says to verify, validate, check, sign off or "make sure it works" for a ported or newly added package, before committing or pushing a port, or asks if a package is ready, done or green, even if they do not say port. Runs lint, dependency and contract checks, build and tests for the package and its dependents, compares old and new behavior with the recorded outputs, smoke-tests the launch file, checks that no source repo references or credit lines leaked in, lists what is untested on hardware, updates the status table and commits. Reports honestly, never claims what it did not run.
---

# port-verify

Steps 7 and 8 of porting. A port is done only when this passes. The point is evidence: every line of the
result says what was run and what it returned, and anything not run is said to be not run.

## Ground rules

- Never touch hardware. Simulation, fakes and recorded bags only. Cap anything long with a timeout, and
  stop every node, simulator or launch you start.
- Do not weaken a check to make it pass. A failing test is fixed in the code, or the test is corrected
  with a reason. If a check cannot be satisfied after genuinely different attempts, stop and tell the maintainer.
- Local results go in `../porting/<package>/verify.md`, which also holds the source
  commit. The monorepo never names the source repos.
- Commit locally, no tool or author credit lines, and do not push without the maintainer's approval. Prose uses
  commas and periods, no em dashes.

## Steps

1. **Standard checks** (needs Ubuntu 24.04 with ROS 2 Jazzy):
   `bash .claude/skills/port-verify/scripts/verify_package.sh <package> [repo_dir]`
   It runs pre-commit, `.claude/tools/dep_lint.py`, `.claude/tools/contract_check.py`, `.claude/tools/test_check.py`, the file size and LFS checks,
   `colcon build` for the package and what it depends on, `colcon test` for the package, and a build and
   test of everything that depends on it. It prints a table and exits 1 on any failure. A failure shows
   the last lines of output, so re-run the failing command by hand for the full text.
2. **Behavior against the old code.** If `porting/<package>/golden/` has recordings, run
   `golden.py check` for each against the new module (see the `characterize` skill). Every difference is
   explained as an intended fix with its bug id, or it is a mistake and gets fixed. Zero unexplained
   differences is the gate.
3. **Run it.** Launch the package's launch file headless with a timeout, for example
   `timeout 30 ros2 launch <pkg> <file>`, in the background. Then check that the nodes are up
   (`ros2 node list`), the expected topics exist with the right types (`ros2 topic info -v <topic>`)
   and match `contract.yaml` next to the package, parameters load (`ros2 param list`), and the log has no errors
   or warnings that are not expected. Publish a fake input and check an output where that is cheap.
   Stop everything afterwards and confirm no process is left (`pgrep -fa ros2`).
4. **Simulation test** when one exists or the package is simulation or autonomy: run it headless with a
   hard time limit, record the pass criterion and the result. If it cannot run here (no GPU, no display)
   say so, and do not mark it passed.
5. **Leak checks.** In the monorepo, search for what must not be there, and fix any hit:
   - source names: `grep -rIiE "<each directory name under ../sources>" . --exclude-dir=.git`
   - tool or author credit text: `grep -rIiE "claude|anthropic|co-authored-by|generated with" . --exclude-dir=.git`
     and the same over `git log --format=%B` for the new commits
   - secrets and device-specific values: passwords, SSIDs, IP addresses, home paths, `/dev/` names that
     are not parameters
   - junk: `.pyc`, build output, logs, files over 2 MB not in LFS
6. **Requirements still open.** List every `ask` item from the review and bug reports that is not
   resolved, and every behavior that can only be checked on the real rover or with real sensors. This is
   the "untested on hardware" list, and it goes in the package README too.
7. **Write `verify.md`:** package, monorepo commit, source commit, date, each check with the command and
   its result, the golden comparison summary, the launch and simulation results, leak check results, open
   items, untested on hardware. Facts and numbers only, from what you ran.
8. **Record.** Set the package row in the root README to `done` (or leave it `in progress` if any `ask`
   remains), then commit locally with a subject like `Mark <package> as ported`. If the port commit is not
   made yet, include the status change in it.
9. **Report back** in a few lines: pass or fail, anything not run and why, open items, and the commit
   hashes waiting for a push.

## Judgement calls

- "Not run" is a valid, honest result. "Passed" must come from a command you ran in this session.
- If CI would run something you cannot run here (the multi-arch Docker build, for example), say so, and
  look at the CI result after the push.
- A green build with no real tests proves little. If the package has only the template test, say that
  the logic is untested and send it back to `characterize`.
- Failing checks that are not caused by this port (another package is already broken) are reported as
  such, with evidence, and are not fixed silently inside this commit.
