# Hard cases

Each case states the actual behaviour and keeps every fact, condition and level of severity.

## Hardware warnings

Write three parts in this order: hazard, consequence, action. Put the warning where the reader makes the change.
For the direction settings of a steering motor:

> **Warning: a wrong `invert` and `sensor_sign` pair drives the joint into its mechanical end.**
> The motor's `invert` and the angle sensor's `sensor_sign` are set separately. With a wrong pair, the position
> loop drives the joint away from its target, and the limit switch only writes a log line. After any change:
>
> 1. Lift the wheels off the ground and keep the hardware e-stop in reach.
> 2. Turn the joint by hand and check that its angle counts in the expected direction.
> 3. Send one small command and check that the joint stops at the target.

Ask the package owner to review a rewritten warning.

## Limit of a safety function

Say what the function reaches, then what happens outside that reach.

> **The brake reaches running boards only.** A hung board keeps its last output.

## Test status

Say how far testing got and which step is still ahead.

> **Tested in software only.** The first run on the rover is still ahead.

## Tempting mistake

Give the correct action and what the shortcut would cause.

> Read the cell count off your own battery: a wrong `cells` gives a wrong low voltage limit.

## Prohibition

State the required path or the required place.

> Every change reaches `main` through a pull request.

> Keep credentials outside the repository.

## Known gap

Use the heading "Open work". Each item states today's behaviour and the missing piece.

> The battery warning reaches the log only. Open: a topic that the operator screen can show.

## Refusal

Say what succeeds, or what is refused and under which condition.

> Switching off always succeeds.

> An unknown name refuses the whole request.
