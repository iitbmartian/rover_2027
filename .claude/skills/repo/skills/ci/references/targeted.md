# Selection and the gate

`src/tests/tools/run/affected.py <base>` compares `HEAD` with the base and prints what CI will test: `packages`,
`names`, `compare`, `boards`, `projects`, `chips`, `build` and `ignore`. It reads committed files. A targeted run
[builds only](../../../../../../docs/ci/selection.md#what-a-targeted-run-builds) what its tests need.

| Changed | Stages 2 and 3 cover |
|---|---|
| `docs/`, any `*.md`, `.claude/skills/`, issue templates | none |
| `src/<group>/<package>` | the package, its dependents, and the suites that read any of them |
| `src/tests/<layer>/<group>/<package>` | that suite, and the suites that read the package |
| `src/tests/ros2/system/<name>` | as the suite of `rover_bringup` |
| root files, `.github`, `docker`, `deps`, `tools`, shared test code, unknown paths | all |
| push to `main`, weekly Monday, manual | all |

Board selection is in [what a change runs](../../../../../../docs/ci/selection.md#boards). A file in a folder that
`firmware/<chip>/imported.txt` lists selects that imported project, and `imported.txt` every project of its chip;
`project_build.py` compiles them and runs their host tests in `3 firmware`. A pull request that selects everything
still builds only the imported projects it touches.
A system suite runs when a package in its `expectations.yaml` is selected.
`1 lint` always covers the whole repository.

## Gate

`src/tests/tools/run/gate.py` passes when:

- `scope` and `lint` succeeded,
- `unit` and `ros2` succeeded, or were skipped because the selection was empty,
- `firmware` succeeded, or was skipped because no chip was selected (no board and no imported project).

A failed or cancelled job fails the gate. The gate then judges coverage with `coverage_check.py`, on the rules in
[test:write](../../../../test/skills/write/SKILL.md#coverage). A narrowed run compares the `compare` packages
alone. While `main` has no stored result, package numbers are reported and pass. A `gh` command that fails in
`baseline_fetch.py` fails the gate.

**`ci.yml` runs without a `paths:` filter.** A filtered workflow would leave a required check pending forever, so
selection happens through job `if:` conditions.
