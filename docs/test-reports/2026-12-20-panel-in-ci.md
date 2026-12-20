# Panel tests in CI, 2026-12-20

`2 unit` now runs `src/tests/tools/panel`. Its commands were run on a laptop with Ubuntu 24.04 and ROS 2 Jazzy, with an
empty home folder and four workers.

| Check | Result |
|---|---|
| `rover setup --panel` in an empty home folder | makes `~/.rover/venv` with Textual 8.2.8 |
| panel tests, four workers, one file each | 134 passed in 66 s, none skipped |
| panel tests, one after the other | 134 passed in 247 s |
| `test_cli*.py` and `test_workflows.py` | 150 passed |
| repository rules | 0 problems |
| `actionlint` | not run here, it is not installed; `1 lint` runs it |

Not tested here: the CI container. The first run of the pull request shows it.
