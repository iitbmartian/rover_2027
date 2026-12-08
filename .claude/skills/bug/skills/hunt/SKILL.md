---
name: hunt
description: >-
  Writes tests that try to break code. Use to stress, fuzz, break or harden a package or node, find bugs or edge
  cases, or ask "what could go wrong". Fakes, bags and sim only.
argument-hint: "[package, node or file]"
---

# Hunting for bugs

A suspicion becomes a bug when a test reproduces it. The result is a short list of confirmed bugs, each with a
failing test, and a list of what stayed untested. [bug:fix](../fix/SKILL.md) repairs them. For a fault already
seen on a running system, start with [ros2:debug](../../../ros2/skills/debug/SKILL.md).

## Ground

- Run unit tests, fakes, recorded bags and the simulator. A person operates real hardware, its command topics
  and its CAN, serial and camera devices. List a check that needs hardware as untested.
- Hunt either in a fresh source clone under `../sources/`, to learn what a port must fix, or in the package under
  `src/`. State which, with the commit. The code under test stays unchanged.
- Give every test a timeout, cap every ROS process, and stop each node or launch you started.
- Old source names, URLs and commit ids stay in `../porting/`.

| Result | Place |
|---|---|
| report | `../porting/<package>/bugs.md`, local |
| tests against old source | `../porting/<package>/bug_tests/`, moved into the suite by `bug:fix` |
| tests against monorepo code | `src/tests/<layer>/<group>/<package>/`, with a layer marker ([test:write](../../../test/skills/write/SKILL.md)) |

## Hypotheses

1. Read `inventory.md` and `review.md` in `../porting/<package>/` when they exist.
2. Trace the command path (what can make the rover move) and the input path (sensors, joystick, CAN). Faults on
   the command path matter most.
3. Read the code against [references/failure-modes.md](references/failure-modes.md) and write specific, testable
   suspicions: "a `dt` of 0 divides by zero in `DrivePID.update`", "the output holds when `joy` stops".
4. Prefer faults that can happen. A joystick axis or a parameter can plausibly be NaN or zero, while an integer
   encoder count from CAN stays a number. Skip inputs the caller can never send, unless a config error could send
   them past missing validation.

## Break it

Start from the [edge case list](../../../test/skills/write/references/edge-cases.md). Doubles live under
`src/tests/` ([fakes](../../../test/skills/write/references/fakes.md)).

**Plain logic**, one call at a time (Linux, standard library):

```bash
python3 -I .claude/skills/bug/skills/hunt/scripts/fuzz_callable.py --file <module.py> \
  --target <func or Class.method> [--init '{...}'] [--warmup '{...}'] [--values '{...}'] [--fixed '{...}']
```

It reports exceptions, hangs, NaN that comes out as a normal value and non-finite results from finite inputs.
`--warmup` primes code whose first call only stores state, `--values` gives realistic ranges, and `--types` adds
wrong types. For a module that imports ROS packages, source ROS and drop `-I`, which ignores `PYTHONPATH`.

**State over many calls** needs a hand-written `pytest` sequence with fixed numbers: integral windup, counter
rollover, drift, a long gap, the first call, a command that stays above zero.

**Nodes:** inject the failure with a fake neighbour (`rover_test_utils`) or `launch_testing`. Try silent input,
stale or out-of-order stamps, NaN or wrong-size fields, wrong `frame_id`, late start or restart, invalid parameter,
QoS mismatch, shutdown during a callback. Assert that the node survives, logs clearly and leaves a safe output.
Keep each test small and quick.

Logic locked inside callbacks of unported source needs no simulator. Build it in a scratch workspace, spin
the real node class in a background `SingleThreadedExecutor`, and drive it from a probe node. Isolate it with its
own `ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, and fake any service it waits for.

## Confirm

- Each confirmed bug has a test that fails for the stated reason.
- A hypothesis without a failing test is "suspected", with what would settle it.
- Unclear intended behaviour is a question for the maintainer.
- Group variants of one cause as one bug, with one clear test.
- State how reachable each bug is. For a node that should fail safe, state what safe means (zero velocity, hold
  last, stop publishing) and whether the code does it today.

## Report

Write `bugs.md`:

```
# Bugs: <package>
Tested: <source or monorepo commit>, date, commands

## Summary            what is solid, what is weak, the one to fix first
## Confirmed
| id | severity | where (file:line) | what happens | test (name, command, failing output) | cause | proposed fix | handling |
## Suspected, not reproduced
| id | where | why suspected | what would settle it (hardware, sim run, bag) |
## Not tested         anything needing hardware or more time
## Questions for the maintainer    each with a recommended answer
```

| Severity | Meaning |
|---|---|
| critical | moves the rover wrongly or keeps it from stopping: NaN becomes full throttle, input dies and motion goes on |
| high | crashes or deadlocks a node |
| medium | wrong output in a reachable case |
| low | unlikely or cosmetic |

`handling` is `fix` for one obvious correction and `question` when intended behaviour or a default would change.

Reply in a few lines: confirmed count by severity, the worst one in plain words, what is untested, the questions.
