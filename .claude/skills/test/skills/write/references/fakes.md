# Fakes

**Every mock and fake lives under `src/tests/`.** A main package holds run-time code alone. The mock adapter and the
fake wheels predate the rule and move in the later code reorganisation.

| A double used by | Goes in |
|---|---|
| one test file | that file |
| two or more files | `src/tests/support/fakes/`, on the import path through `src/tests/pytest.ini` |
| the ROS tests of many packages | `src/tests/support/rover_test_utils/` |
| the firmware board tests | `src/tests/support/boards/` |

## Shared ROS helpers

[rover_test_utils](../../../../../../src/tests/support/rover_test_utils/README.md) provides the `ros` fixture,
`Probe` as a fake neighbour, `wait_for`, `ClockPublisher`, `NodeProcess`, `assert_clean_exit`,
`contract_problems`, `unknown_parameters` and `frames.tree_problems`. Its README lists them.

## Writing one

- Fake the boundary: bus, serial port, clock, neighbouring node. Use the real class under test.
- Let the class take its collaborator as an argument, so the test passes the fake in.
- A fake node takes its names from the config files, since defaults live only there: a names file by
  `file_overrides("<node>", NAMES)`, board topics from `ConfigLoader().load().topic_pattern("rx")`.
- Pass time in as an argument, or publish it with `ClockPublisher`.
- A fake follows the real thing's protocol: take frame layouts and units from the code or the datasheet.
- A simulator or mock stands in for the boards, not for the control package above them: it answers on the board topics
  (`hw/<board>/state`, `health`) as the board nodes do, so the control package runs unchanged on every target.
