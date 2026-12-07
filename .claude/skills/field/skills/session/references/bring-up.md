# Bring-up order

From power to a first slow motion. Wheels are off the ground and joints unloaded or supported until the last stage.
A stage passes before the next one starts.

| # | Stage | Passes when |
|---|---|---|
| 1 | Power off: supports, wiring, connectors, polarity, bus termination | the operator has looked at each |
| 2 | Stop: how motor power is cut | the operator can reach it and has tried it |
| 3 | Logic power only, motor power off | boards and computer start, nothing heats |
| 4 | Link: interface up at the configured bit rate | error counters stay at zero |
| 5 | Listen: boards report | every expected board is heard and healthy |
| 6 | Sensors, moved by hand | only the matching reading changes, in the expected direction and unit |
| 7 | Command path with motor power off: arm, command, stop | frames carry the expected bytes; the stop gives zero |
| 8 | Motor power, zero command | everything stays still |
| 9 | One actuator, smallest command, short | it turns the expected way and stops on release |
| 10 | Stops: software stop, command silence, node killed, link unplugged, power cut | the output reaches its safe state each time |
| 11 | The remaining actuators, one at a time | as stage 9 |
| 12 | Together at a low limit, still lifted | motion matches the command |
| 13 | On the ground, slow, in a clear area | stops as it did when lifted |

Rules:

- Set the limit low in the config before the first motion, and note the value to restore.
- A board that moves on its own timeout is tested for it in stage 10. When it lacks one, write that on the run sheet.
- Rewiring, flashing or a changed direction setting sends that actuator back to stage 6.
- Project checks that precede every run belong on the sheet: search the package docs for them.
- Radio links and range are their own session, after the wired one passes.
