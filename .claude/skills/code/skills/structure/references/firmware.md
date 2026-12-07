# Firmware

## Board folders

One folder for each board under `firmware/stm32/` or `firmware/esp32/`, named for the board's job. Boards that
differ only in an id share one project, with the id chosen at build time.

## Logic and drivers

Inside a board, group by feature. Logic that runs without hardware (frame parsing, limits, timeouts) has its own
files, testable on a laptop, beside the driver that calls it.

## Configuration

A board runs from compiled values. Its data values
([one rule](../../../../../../docs/structure/parameters.md#one-rule)) sit in one configuration header for each board,
kept by hand. A YAML file for that board holds the same values, and a test compares the two. Code reads the names,
and a missing value stops the build with `#error`.

## Generated code

CubeMX owns the layout of its folders and files. Add feature folders for your own files. Inside generated files,
write between `USER CODE BEGIN` and `USER CODE END`, so regenerating keeps the code.

How a board must behave (timeouts, safe states) is in
[firmware:structure](../../../../firmware/skills/structure/SKILL.md).
