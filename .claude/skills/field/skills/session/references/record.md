# Record

One file per session in [docs/field](../../../../../../docs/field/README.md), which lists what it holds. It is the run
sheet with the results filled in.

## Results

- Write the operator's observation, with numbers and exact error text. Mark each step pass, fail or not run.
- Keep the observation apart from the interpretation. A guess at a cause is labelled "suspected".
- Quote a log or bag only after reading it.

## Faults

| Field | Holds |
|---|---|
| Impact | what moved, broke or was blocked |
| Timeline | what was done and seen, in order |
| Evidence | log lines, bag name and time |
| Action on site | how it was stopped or worked around |
| Cause | proven, suspected or open |
| Next | issue, test or owner |

Describe what the system allowed, so the next change is to a check, a limit or a step.

## Untested lines

List each line the session closed, with the step that shows it, and each line it left open with the reason. A line
is closed for the hardware, version and conditions tested; state them.
