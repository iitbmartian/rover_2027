# Ids and frame classes

How a bus id is built, how the files in `configs/can/` describe the frames, and why the code knows no message by name.
Back to the [CAN overview](README.md).

## Id layout

A standard CAN frame has an 11 bit id. The id is `(node_id << id_shift) | type`, with `id_shift: 5` in
`configs/can/buses.yaml`: the low five bits are the type, the rest is the board. So an id names the board and the
message at once, and the arbitration of CAN gives a lower node and type priority on the wire. For an illustrative board
`b2` with node id 2, a frame of type 9 has the id `2 << 5 | 9 = 0x049`.

Node ids come from `configs/can/boards.yaml` and a node id is unique on its bus. The frames of a class are in
the same file, under `classes.<class>.frames`. The table shows an illustrative class `motor` for a board `b1` with node id 1; the
types and meanings are examples, and the real ones are in the class:

| Frame | Type | `b1` id | Direction | Meaning |
|---|---|---|---|---|
| `heartbeat` | 2 | `0x022` | to board | two numbers, to be summed |
| `readings` | 4 | `0x024` | from board | measured values |
| `heartbeat_reply` | 6 | `0x026` | from board | the sum, state bits, protocol version, config hash |
| `setpoint` | 9 | `0x029` | to board | a command with a sequence number |
| `report` | 10 | `0x02A` | from board | a one-off report |

Data is little endian: `value = raw * scale`, each field at its `offset` with its `type`, and `invalid` marks an
unknown raw value. A `mask` picks the bits of the raw value that count and shifts them down to bit 0, so fields with
masks that share no bit can share a byte; `invalid` is compared after the mask. Decoding by hand: [debugging](debugging.md#decode-a-frame).

## What the code does with an id

The packing lives in `src/frame/` (`make_id`, `id_node`, `id_type`). The driver uses the node part to find the board of
any frame (receive filter, board gate, stops that drop what waits for a board) and the type part to find the rule of
the frame in the board's class. The manager and the supervisor use the same two functions and the same classes.

## Frame classes

A class lists the frames of every board of that class, in both directions, plus `settings` shared with the
firmware. Each board of `boards.yaml` names its class.

| Key | Meaning |
|---|---|
| `type` | message type, unique in the class and direction, below `1 << id_shift` |
| `kind` | tx only. `command`: one slot per board and type, the newest waiting one is sent. `event`: all, in order. `stop`: goes first |
| `length` | data bytes, 0 to 8. Other lengths are refused |
| `safe` | optional, `command` or `stop` only: `length` bytes sent on silence and exit |
| `at_start` | default `true`. `false`: the safe frame is sent only after the message was used |
| `cancels` | optional list of messages of the same class: sending this one stops their safe frames on that board |
| `period`, `timeout` | rx frames: the period the board sends at, and how old the newest may be |
| `heartbeat` block: `request`, `reply`, `period`, `timeout`, `value_max` | read by the board node and the supervisor, not by the driver: the tx frame the board answers with the sum of its bytes, the rx frame that shows the board lives, the period of the request, how late the reply may be, and the largest number the request bytes count up to |

Why these keys: the driver is generic. It must know, per message, whether an old copy may be replaced (`command`),
whether order matters (`event`), whether it must get through first (`stop`) and what a safe board looks like (`safe`).
Everything else, such as what a byte means, belongs to the node that reads or writes the topic. The safe frame of a
message is whatever its class defines, and the driver sends those bytes without knowing what they mean.

A type listed in both directions is told apart by its length, so the two lengths differ. A frame of length 0 cannot be
a safe frame. The classes that exist are the keys of `classes` in `configs/can/boards.yaml`.

## From the YAML to the nodes

`rover_configs` builds the parameters at build time: the driver gets, per class, the tx frames with `type`, `kind`,
`length`, `safe`, `at_start` and `cancels`; the manager gets the rx and tx names and `message.<name>.type` and
`.length`; the supervisor gets the full layouts for decoding and the heartbeat names of each class. A board node gets
the rules of its own board ([rover_can_boards](../../src/hardware/can_bus/rover_can_boards/README.md)).
Each node validates what it receives and stops with the parameter name when a value does not fit, for example an
unknown `kind` or a length above 8.

## Adding or changing a message

Edit [configs/](../../configs/README.md), build `rover_configs` and restart. A frame goes under `frames:` of its
class, a board under `boards:` of `configs/can/boards.yaml`, and its `can/<name>/rx` and `can/<name>/tx` topics follow from
`defaults.topics` of `boards.yaml`. What the data bytes mean is in the code that reads `can/<device>/rx` or writes `can/<device>/tx`, so
change that and the firmware too ([files that must match](README.md#files-that-must-match-the-firmware)).
