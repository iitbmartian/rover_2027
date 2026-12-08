# Decision record

Save as `docs/reports/YYYY-MM-DD-<topic>.md`. Write one for a choice that is costly to reverse or likely to be asked
about again: a bus, a library, an interface, a package boundary, a safety behaviour.

The person makes the choice. Until they do, the status is `proposed`. An accepted record keeps its text: a changed
choice gets a new record, and the old one gets `superseded by <link>`. The present behaviour also goes in the package
README or its `docs/` page.

```markdown
# Decision: <choice in a few words>

Type: decision record. Date: <YYYY-MM-DD>. Status: proposed | accepted | superseded by <link>. Deciders: <logins>.

## Summary
<The choice and its main reason, in two sentences.>

## Context
<The problem and constraints, as facts with sources: measurements, versions, files, datasheets.
Mark an assumption as "unverified".>

## Options
| Option | For | Against |
|---|---|---|

## Decision
<What is chosen and why it beats the others.>

## Consequences
<Impact: what gets easier, what gets harder, who has to change what, risks accepted.>

## Verification
<The test, measurement or review that shows the choice works, with its result if run.>

## Not verified
<Each open claim and what would settle it.>

## Revisit when
<The observation that would reopen the choice.>

## Follow-ups
| Action | Done when | Owner |
|---|---|---|
```
