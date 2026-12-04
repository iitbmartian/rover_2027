---
name: esp32-change
description: Fix or add something in ESP32 firmware under firmware/esp32 safely. Use this whenever the user asks to change, fix, extend or write code for an ESP32 board, such as the biobox, including Wi-Fi, web sockets, sensors and servos.
---

# esp32-change

Follow `firmware-structure`. Plan first and wait for approval if behaviour, pins or the messages change.

1. Write down the messages between the board and the computer (names, units, rate) before changing them, and change
   both ends together.
2. The link will drop: reconnect without blocking, and put actuators in a safe state when commands stop.
3. `loop()` never waits: use `millis()` timers. Keep the watchdog fed by real progress, not from a timer.
4. Wi-Fi name and password come from `secrets.h` (ignored by git); keep `secrets.example.h` up to date.
5. Check: `scan.py` of `firmware-review`, `cppcheck`, a build (`arduino-cli` or PlatformIO, with library versions
   pinned in the project). Test the messages on the laptop against a stand in for the board. If nothing could be
   built, say so.
6. Hand over a bench test for a person: how to flash, what to see on the serial port, what happens when Wi-Fi is cut.

Never flash a board or claim it works on hardware. Commit locally, no push without approval.
