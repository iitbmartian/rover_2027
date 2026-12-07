# Rewrites

Pairs for editing old prose. An ellipsis marks words left out of a quote.

## R1. Positive statement

- Before: "Which sensors to start is decided here, not by a condition on each node."
- After: "Choose the sensors to start here."

A following sentence that gives the reason stays with it.

## R2. Written for the file's reader

- Before: `Kept although unused (decided): the current logger ...`
- After: "Also in the package, unused today: the current logger ..."

## R3. Present tense of the code

- Before: "## Motor driver (formerly pwm_node)"
- After: "## Motor driver"

## R4. What the thing is, first

- Before: "Everything the motors are ordered to do ... what the boards say is read by the sensor package, and the bus
  belongs to the bus package."
- After: "The command side of the motors: it turns speed commands into bus frames. The sensor package reads the
  boards. The bus package owns the bus."

## R5. One idea per sentence

- Before: "False on purpose, unlike the other blocks. The timeout counts real time ... so it would stretch or, if the
  simulator clock is ever absent, never expire at all -- the motor would keep running."
- After: "Wall time: the command timeout expires on this clock. Sim time can lag it, and stays at zero until the
  simulator clock arrives, which would keep the motor running."

## R6. One home for each fact

- Before: the heartbeat is explained under the motor board and again under the battery board.
- After: one "Heartbeat" paragraph covers both boards.

## R7. Short table cells

- Before: one table cell of about 130 words for `require_zero_after_stop`.
- After, the cell: "After a start or e-stop, refuses motion until a zero command or a pause. `false`: sends at once."
- After, below the table: "A pause is two commands more than `pause_as_zero` apart, so a nonzero first command
  stays refused however late it arrives. A zero command is always obeyed."

## Hard cases

| Case | Before | After |
|---|---|---|
| Safety limit | "A hung board gets no e-stop either" | "The e-stop reaches running boards only." |
| Test status | "Nothing here has been run on the hardware." | "Tested in software only." |
| Tempting mistake | "do not copy the value from elsewhere" | "Read the cell count off your own battery" |
| Prohibition | "Nothing goes straight to `main`." | "Every change reaches `main` through a pull request." |
| Prohibition | "No credentials." | "Keep credentials outside the repository." |
| Known gap | "Not done yet" | "Open work" |
| Refusal | "Switching off is never refused." | "Switching off always succeeds." |
| Warning | "**Nothing in software stops it**" | see [hard-cases.md](hard-cases.md#hardware-warnings) |
