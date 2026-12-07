---
name: review
description: >-
  Finds faults in STM32 or ESP32 code, with file and line. Use to check, review or audit board or embedded code
  before it is trusted on the rover. Read only.
---

# Review board code

Read only. Report first, and fix when the person asks. The rules behind the table are in
[firmware:structure](../structure/SKILL.md).

1. Run the quick scan for passwords in the code and for delays:
   `python3 .claude/skills/firmware/skills/review/scripts/scan.py <folder>`
2. Run `cppcheck --enable=warning,style,portability --quiet <own source folders>`, leaving vendor drivers out.
   If `cppcheck` is missing, say so in the report.
3. For code that uses CAN, follow [firmware:can-protocol](../can-protocol/SKILL.md).
4. Read the main loop, every interrupt and every command handler:

| Check | Typical fault |
|---|---|
| ids | two boards answer the same id |
| command timeout | a motor keeps running when commands stop |
| start up | a motor moves, or the board blocks waiting for a message |
| recovery | a failed bus or sensor start is never retried |
| received data | length unchecked, values unlimited |
| sent data | truncated to 8 bits, byte order or scale unclear |
| clocks | bit timing that does not fit the crystal fitted |
| timers | code and `.ioc` disagree, so regenerating changes behaviour |
| inputs | limit switch pins without a pull resistor |
| blocking | delays or endless waits in the loop, work in interrupts |

5. Report a table: [severity](../../../code/skills/design-review/references/rules.md#severity), file:line, what goes wrong on the rover, how to show it, suggested fix.

## Check

Each finding says how it is known: read in the code, shown by a run, or in need of hardware to confirm. "Confirmed"
is for findings shown by a run.
