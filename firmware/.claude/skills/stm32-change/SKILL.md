---
name: stm32-change
description: Fix or add something in STM32 firmware under firmware/stm32 safely. Use this whenever the user asks to change, fix, extend or port code for an STM32 board, such as wheel, wrist, base or gripper boards.
---

# stm32-change

Follow `firmware-structure`. Plan first and wait for approval if behaviour, pins, ids or timings change.

1. Say what is wrong or wanted, and how it will be seen on the bus or the board.
2. Smallest change, in own files or inside `USER CODE` blocks. If CAN is touched, follow `can-protocol`.
3. Put the new logic where it needs no hardware, and test it on the laptop.
4. Check: `cppcheck` on the own sources, `scan.py` of `firmware-review`, and a build of every project that shares
   the file (`arm-none-eabi-gcc` through the project's makefile or STM32CubeIDE). If no compiler is installed, say
   that it was not built.
5. List the same change for the sibling projects (one per wheel), or make them one.
6. Hand over a bench test for a person: wheels off the ground, how to flash, what to see in `candump`, how to stop.

Never flash a board or claim it works on hardware. Commit locally, no push without approval.
