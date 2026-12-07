---
name: test
description: >-
  ROS 2 test mechanics, bags and colcon. Use to record or replay data, read colcon results, or when a build
  misbehaves. Writing tests: test:write.
---

# Running, recording and building

How tests are written, which layer they take and what they cover is
[test:write](../../../test/skills/write/SKILL.md), with worked patterns in
[layers.md](../../../test/skills/write/references/layers.md). Tests use fakes, recorded bags or the simulator. A
person flashes, powers and moves real hardware.

## Commands

| Goal | Command |
|---|---|
| everything through colcon | `./rover test` |
| one package | `./rover test <package>` |
| one stage | `./rover test unit` (`ros2`, `sim`, `lint`, `coverage`) |
| one layer | `./rover test --layer rostest` (`unit`, `ros`, `ros2`, `sim`) |
| build | `./rover build [package ...]` |
| extra colcon arguments | after `--`: `./rover build <package> -- --event-handlers console_direct+` |
| see what would run | `./rover --dry-run test <package>` |

On Windows use `rover.cmd`. [src/tests/README.md](../../../../../src/tests/README.md) explains each command.

Building and result files: [references/colcon.md](references/colcon.md). Recording and replay:
[references/rosbag.md](references/rosbag.md).

## Check

```bash
./rover test <package>
./rover test lint
```

Report what ran, what passed and which layers stayed unrun.
