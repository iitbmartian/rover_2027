---
name: bug-hunt
description: Actively look for bugs and possible failures in ROS 2 code by writing tests that try to break it, then report what is confirmed. Use this whenever the user asks to test, stress, fuzz, break, harden, or find bugs, crashes, edge cases or failure modes in a package, node or controller, asks "what could go wrong", or before and after porting a package into rover_2027, even if they only say "check this works". Covers bad and extreme inputs, NaN, zero or negative time steps, counter rollover, stale or missing messages, node restarts, bad parameters and shutdown. Writes failing tests as evidence and a report with severity and a proposed fix. Does not move hardware.
---

# bug-hunt

Find faults by trying to cause them. A suspicion is not a bug until a test reproduces it. The output
is a short list of confirmed bugs, each with a failing test, plus an honest list of what could not be
tested. The `bug-fix` skill then fixes the confirmed ones.

## Ground rules

- **Never touch hardware.** Run only unit tests, fakes, recorded bags and the simulator. Do not publish
  to real command topics or open real CAN, serial or camera devices. If a check needs hardware, list it
  as untested.
- **Where to hunt.** Either the fresh source clone under `../sources/` (to learn what
  the port must fix) or the ported package in `src/`. Say which, and give
  the commit. Do not edit the code you are testing.
- **Where results go.**
  - Report: `../porting/<package>/bugs.md`, local only.
  - Tests found on the source: `../porting/<package>/bug_tests/`, to be moved into the
    ported package's suite, `src/tests/rover_tests/<package>_tests/`, by `bug-fix`.
  - Tests found on ported code: the package's suite in the monorepo, `src/tests/rover_tests/<package>_tests/`.
  - No source repo names, URLs or SHAs in the monorepo. No tool or author credit lines anywhere.
- **Bound everything.** Give every test a timeout, run ROS processes with a hard cap, and stop any
  node or launch you started before finishing.
- Prose uses commas and periods, no em dashes.

## Steps

1. **Understand the code first.** Read `inventory.md` and `review.md` if they exist. Find the command
   path (what can make the robot move) and the input path (sensors, joystick, CAN). Faults on the
   command path matter most.
2. **List hypotheses.** Read the code against `references/failure-modes.md` and write down specific,
   testable suspicions, such as "dt of 0 divides by zero in `DrivePID.update`" or "no timeout when
   `/joy` stops". Aim for the ones that could realistically happen.
3. **Test pure logic with the fuzz script,** standard library only:
   `python3 -I .claude/skills/bug-hunt/scripts/fuzz_callable.py --file <module.py> --target <func or Class.method> [--init '{...}'] [--warmup '{...}'] [--values '{...}']`
   If the module imports `rclpy` or another ROS package, source ROS first and run `python3` without `-I`, since `-I` ignores `PYTHONPATH`.
   It tries extreme numbers, NaN, infinity, zero and negatives, and reports exceptions, hangs, NaN that
   comes out as a normal value, and non-finite results from finite inputs. Use `--warmup` when the
   first call only primes state, and `--values` to give realistic ranges so the noise stays low.
   Nodes whose logic sits inside callbacks can still be tested without a simulator: build the package in a scratch workspace, run the real node class in a background `SingleThreadedExecutor`, and feed it with a probe node that publishes fake inputs and records outputs. Use an isolated `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY=1`, and add a fake service node for anything the node waits for.
4. **Write sequence tests for stateful faults** that a single call cannot show: integrator windup,
   counter rollover, drift over many steps, behavior after a long gap, first call after construction,
   command that never returns to zero. Use plain `pytest`, no ROS needed, with fixed numbers.
5. **Inject failures at the ROS level** for nodes (use `launch_testing` or `rclpy` with a fake
   publisher, and `use_sim_time` as needed): input topic goes silent, stale or out-of-order stamps,
   NaN or wrong-size fields, wrong `frame_id`, a node started late or restarted, an invalid parameter
   at startup, a QoS mismatch, shutdown during a callback. Check the node survives, logs clearly, and
   leaves outputs in a safe state. Keep each test small and quick.
6. **Confirm or drop.** Every reported bug has a test that fails for the stated reason. A hypothesis
   with no failing test is "suspected" and goes in its own list with what would settle it. If you cannot
   tell what the right behavior is, that is a question for the maintainer, not a bug.
7. **Report** in `bugs.md`, using the format below, then reply in a few lines: how many confirmed by
   severity, the worst one in plain words, what is untested, and the questions.

## Report format

```
# Bugs: <package>
Tested: <source commit or monorepo commit>, date, how (commands)

## Summary            (what is solid, what is not, the one to fix first)
## Confirmed
| id | severity | where (file:line) | what happens | test (name, command, failing output) | cause | proposed fix | handling |
## Suspected, not reproduced
| id | where | why suspected | what would settle it (hardware, sim run, bag) |
## Not tested           (anything needing hardware or time, listed honestly)
## Questions for the maintainer    (intended behavior unclear, with a recommended answer)
```

Severity: **critical** moves the robot wrongly or cannot be stopped (for example NaN becomes full
throttle, no stop when input dies), **high** crashes or deadlocks a node, **medium** wrong output in a
reachable case, **low** unlikely or cosmetic. The `handling` column uses the same rule as the review:
`fix` for one obvious correction, `question` when the intended behavior or a default would change.

## Judgement calls

- A realistic fault beats an exotic one. An encoder is an integer from CAN, so NaN there is unlikely,
  but a joystick axis or a parameter can plausibly be NaN or zero. Say how reachable each bug is.
- Do not report a crash on inputs the caller can never send, unless nothing validates them and a
  config error could send them.
- Prefer one clear reproducing test over many similar ones. Group variants of one cause as one bug.
- When a node should fail safe, say what safe means for it (zero velocity, hold last, stop publishing)
  and whether the code does that today.
