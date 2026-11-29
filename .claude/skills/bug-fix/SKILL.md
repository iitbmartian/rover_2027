---
name: bug-fix
description: Fix confirmed bugs in rover_2027 code, each with a regression test, and prove the fix did not change normal behavior. Use this whenever the user says to fix, patch, repair, harden or resolve bugs, crashes, failures or issues found by bug-hunt or the design review, or asks to "fix what you found", or when a test is failing in a ported package, even if they do not name a specific bug. Works from the local bugs.md report, makes the smallest correct change, runs lint, dependency and contract checks, builds and tests, and commits locally. Fixes clear bugs by itself and stops to ask when the intended behavior or a default would change.
---

# bug-fix

Turn confirmed bugs into fixed code with a test that would catch the bug coming back. The person
asking for the fix has approved clear fixes. During a port, only what the approved plan lists is fixed.

## Ground rules

- **Work on the monorepo.** Edit code under `src/`. Never edit the source
  clones in `../sources/`. If the bug is in code not yet ported, port the package
  first (or ask), then fix it there.
- **Start from evidence.** Use `../porting/<package>/bugs.md`. Fix only bugs that have a
  failing test. For a suspected bug, run `bug-hunt` first.
- **Commit locally, do not push.** Pushing needs the maintainer's approval each time unless the maintainer has said otherwise
  in this conversation. Work on the group's branch (`simulation`, `autonomy`, ...), never on `main`.
- **Commit identity and wording.** Use the configured git identity. Commit messages carry no tool or
  author credit lines and never name or link the old source repos. Prose uses commas and periods, no
  em dashes.
- Never touch hardware. Tests use fakes, bags or the simulator.

## Steps, per bug

1. **Read the entry** in `bugs.md`: the failing test, the cause, the proposed fix, the handling.
2. **Handling check.** If it says `question`, or you now doubt the intended behavior, stop and put the
   question to the maintainer with a recommended answer and the alternative. Examples that need asking: changing
   a default that alters how the rover drives, choosing between stopping and holding the last command,
   changing a message, topic or package boundary.
3. **Put the test in place.** Move the failing test from `porting/<package>/bug_tests/` into the
   package's suite, `src/tests/<group>/<package>/`, or use the one already there. Name it for the behavior, not the bug id,
   for example `test_nan_throttle_commands_zero`. Run it and confirm it fails for the stated reason.
4. **Make the smallest fix** that removes the cause, not only the symptom. For input faults, validate at
   the boundary where bad data enters and choose the fail-safe result (zero command, refuse to start,
   drop the message), and say what it is in a one-line comment that explains why. Do not refactor
   unrelated code in the same change.
5. **Prove it.**
   - the new test passes
   - the package's tests pass: `colcon test --packages-select <pkg>` then `colcon test-result --verbose`
   - lint is clean: `pre-commit run --all-files` (or the changed files), `python3 .claude/tools/dep_lint.py`,
     `python3 .claude/tools/contract_check.py`, `python3 .claude/tools/test_check.py`
   - **normal behavior is unchanged.** For logic with numbers, add or run a comparison test that feeds
     a grid of ordinary inputs to the old and new code and checks the outputs match. If they differ on
     normal inputs, the fix has gone too far, so narrow it or ask. A safety fix must never cost ordinary
     operation.
6. **Commit** one bug, or a few closely related ones, per commit. Message: a short subject saying what
   was wrong and what now happens, then one or two lines of why. Mention the test by name.
7. **Update `bugs.md`:** status `fixed`, the commit hash, the test name, and how it was verified. List
   anything that could only be checked on hardware as still open.
8. **Report back** briefly: what was fixed, what was verified, anything asked or left open, and the
   commit hashes waiting for a push.

## Judgement calls

- If two bugs share a cause, fix the cause once and test both symptoms.
- If the fix needs a new parameter, give it a default that keeps current behavior, declare it in the
  config file, and note it in the package README.
- A fix that makes a failing test pass by loosening the test is not a fix. Change a test only when the
  test was wrong, and say why.
- If a fix cannot be verified without hardware, make it anyway when it is clearly safe, mark it
  "unverified on hardware" in `bugs.md`, and keep it on the list for the real rover tests.
- Keep going through the list. Stop only for a `question` item, a failing check you cannot resolve after
  genuinely different approaches, or a push.
