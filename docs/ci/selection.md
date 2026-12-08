# What a change runs

[affected.py](../../src/tests/tools/run/affected.py) decides what `2 unit`, `3 ros2` and `3 firmware` test. See its
answer for your committed changes:

```bash
python3 src/tests/tools/run/affected.py origin/main
```

`1 lint` covers the whole repository every time.

## Whole run

![A push to main, weekly or manual run tests everything. A pull request tests everything when any changed file selects everything, otherwise the sum of what each file selects.](diagrams/run-scope.svg)

A push to `main`, a weekly run and a manual run test everything. A pull request tests the sum of what its files
select, or everything when one file selects everything.

## Each changed file

Follow the questions from the top. The first "yes" decides.

![Questions in order for one changed file: text file, under firmware, system or board suite, suite of one package, inside a ROS package. A path that matches none selects everything.](diagrams/file-selection.svg)

In words: a text file selects nothing. A firmware file selects its board, or every board when it sits outside a
board folder. A system suite selects the `rover_bringup` suite, and a board suite its board. A package suite selects
itself and its readers. A package file selects the package, its dependents and their readers. Other paths select
everything.

| Place | Meaning |
|---|---|
| system suite | `src/tests/ros2/system/<name>/` |
| board suite | `src/tests/ros2/firmware/<board>/` |
| suite of one package | `src/tests/<unit\|ros2\|sim>/<group>/<package>/` |
| everything | root files, `.github`, `docker`, `deps`, `tools`, shared test code, `src/tests/tools`, unknown paths |

- A **dependent** is a package whose `package.xml` lists the changed one, directly or through others.
- A suite **reads** a package when its tests import or name it, shared fakes included.
- A system suite runs when a package in its `expectations.yaml` is selected.
- Simulator tests are run by a person, whatever the selection.

## Boards

A file inside a ROS package, a package suite or a system suite can also select boards:

| Changed | Boards |
|---|---|
| anything in the package `rover_can` (codec and driver) | every board |
| a `<board>.yaml` file inside a ROS package | that board |
| a ROS YAML file or driver folder that a `board.yaml` names | that board |

The repository holds no board yet, so `chips` is empty and `3 firmware` is skipped.

## Examples

| Pull request changes | `1 lint` | `2 unit`, `3 ros2` | `3 firmware` today |
|---|---|---|---|
| only `README.md` files and `docs/` | runs | skipped | skipped |
| one package under `src/` | runs | its selection | skipped |
| `tools/` or `.github/` | runs | everything | skipped |

`gate` runs in all three.
