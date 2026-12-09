# Ids and frame classes

How a bus id is built and how the files in `configs/can/` describe the frames. Back to the [CAN overview](README.md).

## Id layout

The bus id is `(node_id << id_shift) | type`, with `id_shift: 5` in `configs/can/buses.yaml`: the low five bits are
the type, the rest the board. `fl` (node 2) motors is `2 << 5 | 9 = 0x049`. Node ids: `fr` 1, `fl` 2, `br` 3,
`bl` 4 on `can0`; `shoulder` 6, `elbow` 7, `base` 8, `wrist` 9, `gripper` 10 on `can1`. Wheel boards, class `wheel`
(`configs/can/classes/wheel.yaml`), shown for `fr`:

| Frame | Type | `fr` id | Direction | Meaning |
|---|---|---|---|---|
| `heartbeat` | 2 | `0x022` | to board | two numbers, to be summed |
| `sensors` | 4 | `0x024` | from board | currents, velocity, steering angle |
| `heartbeat_reply` | 6 | `0x026` | from board | the sum, state bits, protocol version, config hash |
| `motors` | 9 | `0x029` | to board | drive and steer duty, sequence |
| `limit` | 10 | `0x02A` | from board | left and right limit switches |

Data is little endian, `value = raw * scale`, each field at its `offset` with its `type`; `invalid` marks an unknown
value. To decode by hand or with the loader, see [debugging](debugging.md#decode-a-frame).

## Frame classes

A class file lists the frames of every board of that class, in both directions.

| Key | Meaning |
|---|---|
| `type` | message type, unique in the class and direction, below `1 << id_shift` |
| `kind` | `command`: one slot per board and type, the newest waiting one is sent. `event`: all, in order. `stop`: goes first |
| `length` | data bytes, 0 to 8. Other lengths are refused |
| `safe` | optional, `command` or `stop` only: `length` bytes sent on silence and exit |
| `at_start` | default `true`. `false`: the safe frame is sent only after the message was used |
| `cancels` | optional list of messages of the same class: sending this one stops their safe frames on that board |

A type listed in both directions (the wheel's sensor check) is told apart by its length, so the two lengths differ.
A frame of length 0 cannot be a safe frame. What the kinds do is in the [driver](driver.md#latest-command-wins).

## Adding or changing a message

The code knows no message, class or board. Edit [configs/](../../configs/README.md), build `rover_configs` and
restart: a frame goes under `frames:` of its class, a board into `configs/can/nodes.yaml`, and its `can/<name>/rx` and
`can/<name>/tx` topics into `contract.yaml`. What the data bytes mean is in the code that reads `can/<device>/rx` or
writes `can/<device>/tx`, so change that and the firmware too ([files that must match](README.md#files-that-must-match-the-firmware)).
