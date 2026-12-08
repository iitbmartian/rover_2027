# Edge cases

Go through every row and keep the cases a caller, a config file or the hardware can produce. Each kept case gets a
test. Say what safe means before asserting it: zero command, hold, refuse to start or drop the message.

| Subject | Cases |
|---|---|
| numbers | NaN, both infinities, zero, negative, at the limit, just past it, very large, integer where a float is due |
| sign and units | each direction, left against right, rad against deg, m/s against counts |
| arrays and fields | empty, wrong length, wrong order, unknown name, wrong `frame_id` |
| time | `dt` of zero or negative, long gap, first call, stale stamp, out of order, clock jump, paused sim time |
| input flow | silent from the start, stops, resumes, arrives faster than the loop |
| state | every transition, repeated command, latch after restart, command while stopped |
| parameters | missing, wrong type, out of range, unknown key |
| lifecycle | late neighbour, restart, SIGINT, SIGTERM, killed process, shutdown during a callback |
| bus and device | silent, lost, back again, short frame, wrong id, bit flags, counter rollover |
| files | missing, empty, malformed |

Failure patterns to hunt for: [bug:hunt](../../../../bug/skills/hunt/references/failure-modes.md).
