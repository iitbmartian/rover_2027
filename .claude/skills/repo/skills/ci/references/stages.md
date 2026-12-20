# Jobs and steps

Each job also checks out the repository.

| Job id | Name | Runs in | Steps |
|---|---|---|---|
| `scope` | `0 scope` | runner | Select packages and stages |
| `lint` | `1 lint` | runner, C++ checks in `ros:jazzy-ros-base` | Install lint tools, Check files, Check Python, Check Python format, Check extra Python rules, Check C++ style and manifests, Check shell scripts, Check workflows, Check repository rules |
| `unit` | `2 unit` | `ci:<input hash>`, else `ros:jazzy-ros-base` | Install dependencies, Create the virtual CAN bus, Build packages, Test repository tools, Test the terminal panel, Test Python units, Test C++ units, Check CAN bus skips, Keep results |
| `ros2` | `3 ros2 nodes`, `3 ros2 launch` | `ci:<input hash>`, else `ros:jazzy-ros-base` | Install dependencies, Create the virtual CAN bus, Build packages, Check the dependency graph, Test nodes, Test launch files, Test the launched systems, Prove the firmware tests on the sample board, Check the node graph, Check radio bridge skips, Check CAN bus skips, Keep results |
| `firmware` | `3 firmware` | `ci:<input hash>`, else `ros:jazzy-ros-base` | Install dependencies (boards), compilers for the selected chips, Build the imported projects, Create the virtual CAN bus, Build the board drivers, Test the boards (these three for boards), Keep results |
| `gate` | `gate` | runner | Require every stage to pass, Fetch the coverage data, Fetch the coverage of main, Check coverage, Keep the coverage of main |

- Build packages builds the selected names up to `rover_tests`.
- Check the dependency graph prints `colcon graph` and fails on `rosdep check`.
- Check the node graph prints warnings from the launch test graphs and passes.
- Test the launched systems runs `src/tests/ros2/system` and blocks.
- The sample board step runs when everything or `rover_can_bus` is selected.
- A newer push cancels the older run of a pull request. Runs on `main` finish.
- Simulator tests run on a developer machine ([git:pull-request](../../../../git/skills/pull-request/SKILL.md#simulator)).

## Artifacts

`results-unit`, `results-ros2-nodes`, `results-ros2-launch` and `firmware-results` hold `test-results/` and `log/` for 14 days.
`coverage-baseline`, kept for 90 days, is written by runs on `main`.

## Names

| Thing | Pattern |
|---|---|
| job id, job name | `<stage>`, `<n> <stage>` |
| required check | `gate` |
| step | `<Verb> <object>`, such as `Test C++ units` |
| artifact of a stage | `results-<stage>` |
| local command | `rover test <stage>` |
| rule script, its test | `src/tests/tools/lint/<subject>_check.py`, `src/tests/tools/tests/test_<script>.py` |
