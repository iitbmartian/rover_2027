# Start and stop the rover in parts

A **process** is a part of the rover that starts on its own, such as `boards` or `drive`. `rover up` starts the ones
you name and everything they need, each on its own computer.

## Usage

Set up the laptop once: [connect](../connect/README.md#setup).

```bash
rover up drive              # drive, and what it needs: can, boards, joints, brake, loops
rover up teleop             # the joystick, on this laptop
rover up autonomy           # a system: localization and nav, and what they need
rover up nav on:laptop      # nav on this laptop, this time only; the rest on its own computer
rover up drive --plan       # what that would start, in which order and where; starts nothing
rover status                # every process, where it runs and its state; --watch repeats, -v lists the nodes
rover logs boards -f        # follow a log, from the computer that runs it
rover restart drive         # stop and start one process
rover down drive            # stop one process, and what only ran for it
rover down drive --alone    # stop drive and nothing else
rover down                  # stop everything that rover up started
rover up drive --sim gazebo # the same on a simulator, all on this laptop; or --sim unity
rover up drive --sim mock   # the drive stack on a fake rover: no simulator, starts in seconds
```

**`boards` starts the arm's board nodes too.** Tell whoever works on the arm before you start it.

## The processes

<p align="center"><img src="diagrams/processes.svg" alt="can, then boards. arm and loops need boards, drive needs loops, teleop and localization need drive, nav needs localization. health and camera need nothing."></p>

| Process | What it is | Needs | Runs on |
|---|---|---|---|
| `can` | CAN drivers, managers and supervisor | | Pi |
| `boards` | one node per wheel and arm board | `can` | Pi |
| `loops` | angle and speed control of each wheel | `boards` | Pi |
| `drive` | turns a velocity command into wheel setpoints | `loops` | Pi |
| `arm` | arm joint control | `boards` | Pi |
| `teleop` | joystick | `drive` | laptop |
| `localization` | EKF and SLAM | `drive` | Pi |
| `nav` | Nav2 | `localization` | Pi |
| `health` | battery, power box and computer readings | | Pi |
| `camera` | ZED 2i | | nowhere yet, it needs the Jetson |

A **system** is one name for several processes, in every command:

| System | Its processes |
|---|---|
| `mobility` | `drive` |
| `cameras` | `camera` |
| `autonomy` | `localization`, `nav` |

`arm`, `health` and `teleop` are processes with that name.

The list is [processes.yaml](../../configs/stack/processes.yaml): launch file, nodes and needs of each process. Where
each one runs is [computers.yaml](../../configs/stack/computers.yaml). To move one to the NUC, move its name to that line.

To move one for a single start, add `on:<computer>`. It counts for the processes you name; what they need stays on its
own computer. `rover down`, `restart` and `logs` look on every computer with an address, so they take no `on:`.
`rover status` on a third computer still shows the usual place.

## How it decides

`rover up` looks at the running nodes first, so a node never runs twice:

| A process is | `rover up` |
|---|---|
| up | skips it |
| partly up | starts only the missing nodes, or names the fix when the launch file cannot |
| down | starts it and waits until all its nodes show, up to 40 s |

Every computer must have an address before anything starts. The first process that fails ends the start.

A process that already runs with other launch arguments is refused, with the arguments it has.

`rover down <process>` stops it, then the ones below that nobody asked for and nothing running needs. After
`rover up drive`, `rover down drive` also stops `loops`, `boards` and `can`; if you had started `boards` by name, it
and `can` stay. The processes above keep running and show as waiting. `rover restart` touches only the process named.

`rover down` without a name also ends nodes whose launch crashed. It only stops
what `rover up` started on that computer.

## rover up or rover stack

| | `rover up <process>` | `rover stack` |
|---|---|---|
| starts | the parts you name, from the laptop | the whole stack, on the Pi |
| is stopped by | `rover down` | `rover stack stop` |
| guide | this page | [tools/pi](../pi/README.md#5-run-the-stack) |

Use one of them at a time. The dashboard uses `rover stack`, and the panel uses `rover up`.

## Debugging

| You see | Do |
|---|---|
| `was started and its nodes are not all up yet` | wait, or `rover down <process>` |
| `the launch ended: ... never came up` | `rover logs <process>` |
| `also starts ..., which already run` | stop the process that owns them, then start both in one command |
| `was not started by rover on this computer` | stop it where it was started, such as `rover stack stop` |
| `already runs without ...` | `rover down <process>`, then start it with the new arguments |
| `unrecognized arguments: --needed` | the other computer has older code: update its checkout |
| `already runs and was not started on ...` | `rover down <process>`, then start it there |
| `... does not say what was started there` | that computer is off or has older code: run `rover down` on it |
| `did not stop` | run the `kill` line it prints |
| `uses zed, which pi does not have` | move the process in `computers.yaml`, or add what is connected to `provides` |
| `this computer is not named` | `rover connect --setup`, or `--computer laptop` for one command |

Each computer keeps its pid files and logs in `~/.rover`. `rover --dry-run up drive` prints the commands and starts
nothing.

## Where things are

| For | Open |
|---|---|
| one command from start to end | `session.py` |
| reading the two YAML files | `processes.py`, `computers.py` |
| the state of a process, from the ROS graph | `graph.py` |
| the decision to skip, start or refuse | `plan.py` |
| starting and stopping on this computer | `runner.py`, `state.py` |
| the same on another computer | `remote.py` |
| which computer runs a process that `on:` moved | `whereabouts.py` |
| addresses | `network.py`, `own_file.py` |

## Tests

```bash
python3 -m pytest src/tests/tools/tests/test_processes_*.py
```
