# Incident on the rover or hardware

Save as `docs/reports/YYYY-MM-DD-<topic>.md` for unexpected motion, a failed stop, injury, damage, a battery event,
or a fault whose investigation continues after the session. A fault closed on site stays in the session record under
[docs/field](../../../../../../docs/field/README.md), with the fields of
[record.md](../../../../field/skills/session/references/record.md).

**Warning: repeating a hardware fault can injure people and break parts.** A person decides on and performs every
repeat, with a stop in reach. The report is written from their account and the files they hand over.

Write the account soon, while memory is fresh. Include what people saw, expected and did at each point, so the reader
understands why each action made sense then.

```markdown
# <What happened>

Type: incident. Date: <YYYY-MM-DD>. Status: open | fixed | closed. Author: <login>.
Field record: <link or "none">.

## Summary
<What happened, harm or damage, how it was stopped, cause or open.>

## Safety state
<Hazard, consequence, action: what must be done or avoided before the next power-on.>

## Impact
<People, parts damaged, what moved, work blocked.>

## Timeline
| Time | Done or seen | Source (operator, log, video) |
|---|---|---|

## Evidence
| Item | Value |
|---|---|
| Software | commit <hash>, uncommitted changes, parameter files |
| Firmware | <board: version or "unknown"> |
| Setup | <supports, supply and voltage, connected hardware, limits> |
| Captures | <bags, CAN logs, photos: name and where kept> |

<Log lines, verbatim.>

## Cause
- **Root cause:** <proof, or "open">
- **Contributing:** <missing check, limit, step or warning, each with its observation>
- **Hypotheses:** <what would settle each, and whether that needs hardware>

## Response
<How it was detected and stopped, what helped, what slowed it.>

## Fix
<Change to code, setting, wiring or procedure. Mark a workaround as one.>

## Verification
<Who ran what, on which version, what they reported.>

## Not verified
<Each item and why.>

## Follow-ups
| Action | Done when | Owner |
|---|---|---|
```
