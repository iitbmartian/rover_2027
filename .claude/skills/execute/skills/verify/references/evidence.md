# Evidence

Everything sits in the git-ignored `test-results/evidence/<topic>/`.

```text
progress.md                     parts, status, base tree
diff.patch, changed.txt         from in_jazzy.py diff --topic
<run>-<tree7>/summary.md        tree, image, vcan0, scope, one row per rung
<run>-<tree7>/*.log  *.xml      full output and result files
<run>-<tree7>/leads.log         shape, copy and wording leads for a person to judge
<run>-<tree7>/lint-changes.patch   hook auto-fixes, when there are any
```

The tree id ties a result to exact content, so any later edit makes it stale.

## Reporting

Give the tree, the table and the log of each failure. Then state:

- skipped counts and their reason, such as CAN bus tests without `vcan0`
- rungs not run, with what each needs
- what only hardware can show, as a list a person can follow: setup, steps, expected reading, how to stop
