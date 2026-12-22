# The terminal panel

The whole rover in one terminal screen: processes, wheels, boards, parameters and topics.

## Usage

```bash
rover panel                     # the real rover; `rover` alone does the same
rover panel --sim gazebo        # a simulator, or unity
rover panel --demo              # moving sample data, without a rover
```

It needs the Python environment that `rover setup` makes in `~/.rover/venv`, and `rover build` for the real rover.
Capital and small letters do the same everywhere.

## Keys on every screen

| Key | Does |
|---|---|
| **X** | **brake on, or off when it is on** |
| **Ctrl+X** | **stop all processes, after a question** |
| F1 to F6 | change the screen |
| R | start or stop a recording |
| T | next colours |
| V | sounds on or off; the choice lasts |
| Ctrl+L | all events; a line with ♪ says why it beeped |
| ? | help |
| Q | leave the panel; the rover keeps running |

The top bar always shows the brake, battery, CAN buses and processes. The health verdict is on F4.
**Only a person engages the brake.**

## Sounds

A sound says what changed. Nothing brakes or stops because of one.

| When | Sound |
|---|---|
| link to the rover lost | low double beep every 5 s until it is back |
| battery low, by [battery.yaml](../../configs/health/battery.yaml) | two beeps once a minute |
| board lost, health red, a process failed or ended by itself | low tone |
| link or board back, process up | short high tone |
| brake on, brake off | low click, high click |

Each sound has a line in the events, such as `♪ board lost: fl`. Ctrl+L shows them all on any screen.

The tones, the repeats and the volume are in [sounds.yaml](../../configs/stack/sounds.yaml), for the dashboard too. With the
dashboard open on the same laptop, only the dashboard plays. Over SSH the panel rings the terminal's bell.

## The screens

| Screen | Shows | Keys |
|---|---|---|
| F1 Overview | processes, the four wheels and the five arm boards with graphs, command, battery, events | Enter process up or down, F full set, B bench set |
| F2 Run | each process with its nodes, and its live log | U up, D down, E restart, L follow, / filter, Enter nodes |
| F3 Bench | one board by hand, with its readings and a graph | Space stops every board, P this one, W next board, M duty or angle and speed, U wheel loops |
| F4 Hardware | CAN buses, boards, battery, the health of each joint, power box, computers | G start, K stop, E restart a board, D doctor, H health |
| F5 Params | every value: edited, on the rover, in the file | Enter edit, Ctrl+A apply, Ctrl+S save, Ctrl+E apply and restart, Ctrl+Z revert |
| F6 Topics | every topic with its rate | / filter, Enter shows the messages |

**Full set** starts the drive, the arm and the joystick. **Bench set** starts the boards and the Bench node, for F3. Both ask first.

## The Bench (F3)

**Lift the wheels first.** Choose a board, type the values and press a button. No letter key starts a motor.

| Box | On a wheel | On the arm |
|---|---|---|
| M1 | steering duty | motor 1 of the board |
| M2 | drive duty | motor 2, on the wrist |
| Servo | | gripper, 0 to 1; it moves with every run |
| Speed | | shoulder and elbow, motor turns per second |

- The angle and speed of a wheel come from `mobility/joint_states`. They are published only when all four steering angles
  are known; the raw values of the board are always shown.
- A run ends by itself 1 s after the panel, the laptop or the link is gone.
- The limits of the boxes are in [pages.yaml](../pi/bench/pages.yaml). `rover bench` in a terminal has none.

**Save** writes the file on the laptop, then sends only that file over the NUC to the Pi and Jetson, as `rover sync`
would, so the next sync stays clean. It goes while the rover runs, with no build. The file goes straight to the Pi
instead when the NUC is off, the Pi is behind the NUC, or the Pi has files made by hand. The event log names the route. When the Pi does not answer either, the panel says "saved here only" and tries again every 10 s while it is open.
Other values that someone changed on the rover stay.

An arm box shows what the board reports. The shoulder and the elbow (ODrive) report no angle, so their graph is the speed
that the arm controls ask for.

## Drive from F1

| Key | Does |
|---|---|
| W A S D | drive and steer while the key repeats |
| 1 to 4 | steering mode |
| + and - | speed scale |
| J | keys or joystick |

A terminal sends no key release, so the rover stops 0.3 s after the last repeat.

## Debugging

| You see | Do |
|---|---|
| `the panel's environment is missing` | `rover setup` |
| `no Pi is known here` | `rover connect --setup pi` |
| no readings at all | `rover status`: do the processes run, and is the domain 10? |
| a board shows `LOST` | no heartbeat reply for more than 1 s: `rover can doctor` |

## Where things are

| For | Open |
|---|---|
| the app, the tabs and the shared keys | `app.py` |
| one screen | `screens/<name>.py` |
| tables, graphs, boxes and words | `widgets/` |
| what the screens may ask of the rover | `data/hub.py`; the real one is `data/rover_hub.py` |
| the readings, without a terminal | the other files of `data/` |
| the colours, the sets, the versions | `panel` in [config.yaml](../config.yaml) |

A screen reads a snapshot from the hub ten times a second and asks the hub to act. `--demo` and the tests give it a sample
hub, so a screen can be built without a rover.

## Tests

```bash
source install/setup.bash
~/.rover/venv/bin/python -m pytest src/tests/tools/panel
```
