# Reviewer brief

Send these lines alone.

```text
Plan:       <plan path>
Diff:       test-results/evidence/<topic>/diff.patch   (base <tree> to <tree>, plan folder left out)
Run:        python3 .claude/skills/execute/skills/verify/scripts/in_jazzy.py ladder --topic <topic> --clean
Prove red:  python3 .claude/skills/execute/skills/verify/scripts/in_jazzy.py run --base <base> --without <source files> -- <test command>
```

`--without` returns the named files to their base content in the container copy, and removes files that are new. The
next run restores them.

For board code, Run holds the check commands of the firmware change skill, and one line is added:
`Rules: .claude/skills/firmware/skills/structure/SKILL.md, .claude/skills/firmware/skills/review/SKILL.md`. Prove red covers laptop tests; report it as not run
when the board code has none.

Use `py -3` on Windows. On Ubuntu 24.04 with Jazzy, Run holds the `./rover` commands.
