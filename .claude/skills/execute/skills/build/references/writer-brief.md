# Writer brief

A writer starts fresh, so the brief carries everything it needs. Fill every line.

```text
Part <id> of <plan path>: <goal in one line>
Build, with these names:  <skeleton lines of this part>
Behaviour:                <rules, edge cases, safe state, from the plan's decisions>
You own:                  <files you create or edit>
Read:                     <files to follow or call>
Already fixed:            <names and signatures from earlier waves>
Load:                     <test:write, ros2:..., write:code-docs, bug:fix or port:package, as the part needs>
Tests:                    <rows of the plan's test table>; fail first (test:write)
Run:                      <exact command>
```

The command goes through the container copy, for example:

```powershell
py -3 src/tests/tools/local/in_jazzy.py run -- bash -c "tools/rover build <package> && tools/rover test <package>"
```

On Ubuntu 24.04 with Jazzy, give the `tools/rover` commands directly.

The report format is part of the writer's own instructions.
