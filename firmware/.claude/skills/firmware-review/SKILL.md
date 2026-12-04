---
name: firmware-review
description: Look for faults in STM32 or ESP32 code under firmware/ and report them with file and line. Use this whenever the user asks to check, review, audit or find bugs in board or embedded code, or before board code is trusted on the rover.
---

# firmware-review

Read only. Report first, fix only when asked.

1. Run `python3 firmware/.claude/skills/firmware-review/scripts/scan.py <folder>` for the quick hits.
2. Run `cppcheck --enable=warning,style,portability --quiet <own source folders>` (not vendor drivers).
3. If it uses CAN, follow the `can-protocol` skill.
4. Read the main loop, every interrupt and every command handler, and check:

| Check | Typical fault |
|---|---|
| ids | two boards answering the same id |
| command timeout | a motor keeps running when commands stop |
| start up | a motor moves, or the board blocks waiting for a message |
| recovery | a failed bus or sensor start is never retried |
| received data | length not checked, values not limited |
| sent data | truncated to 8 bits, byte order or scale unclear |
| clocks | bit timing that does not fit the crystal fitted |
| timers | code and `.ioc` disagree, so regenerating changes behaviour |
| inputs | limit switch pins without a pull resistor |
| blocking | delays or endless waits in the loop, work in interrupts |

5. Report a table: severity, file:line, what goes wrong on the rover, how to show it, suggested fix. Mark what needs
   hardware to confirm. Do not call something confirmed that was only read.
