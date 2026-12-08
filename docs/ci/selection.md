# What a change runs

[affected.py](../../src/tests/tools/run/affected.py) decides what `2 unit`, `3 ros2` and `3 firmware` test. See its
answer for your committed changes:

```bash
python3 src/tests/tools/run/affected.py origin/main
```

`1 lint` covers the whole repository every time.

## Whole run

```mermaid
flowchart TD
    accTitle: Whether a run tests everything or a selection
    a{Which event?}
    a -->|"push to main, weekly, manual"| all([Test everything])
    a -->|pull request| b{"Does any changed file select everything?"}
    b -->|yes| all
    b -->|no| c([Add up the selection of each file])
```

## Each changed file

Follow the questions from the top. The first "yes" decides.

```mermaid
flowchart TD
    accTitle: What one changed file selects
    a{"Markdown, docs/, .claude/skills/ or issue template?"}
    a -->|yes| none([Nothing])
    a -->|no| b{"Under firmware/?"}
    b -->|yes| c{"Inside a board folder?"}
    c -->|yes| board([That board])
    c -->|no| boards([Every board])
    b -->|no| d{"A system suite or board suite?"}
    d -->|system suite| sys(["The rover_bringup suite"])
    d -->|board suite| board2([That board])
    d -->|no| e{"A test suite of one package?"}
    e -->|yes| suite(["That suite and the suites that read the package"])
    e -->|no| f{"Inside a ROS package?"}
    f -->|yes| pkg(["The package, its dependents and the suites that read them"])
    f -->|no| all([Everything])
```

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
