# Rule scripts

`rover check --rules` runs the scripts listed under `check.rules` in
[tools/config.yaml](../../../../../../tools/config.yaml), from `src/tests/tools/lint/`.

| Script | Requires | Exceptions |
|---|---|---|
| `dep_lint` | imports, includes, `find_package` and launch package names listed in `package.xml`; group layering | `dep_lint_allow.yaml` |
| `contract_check` | well formed `contract.yaml` files | |
| `wiring_check` | one type per name across contracts; each subscribed topic published, or marked `source:` or `gap:` | the contract entry |
| `node_member_check` | no node class sets, defines or assigns on self a name that rclpy's Node uses itself (`context`, `executor`, `_clients`, `_timers` and the like) | |
| `frame_check` | the rover model and every frame name in settings, contracts and launch files match `src/tests/ros2/frames.yaml`; one parent per frame, no loop, one root per target | `known_split` and `other_names` in that file |
| `configs_check` | `configs/` (read by `src/config/rover_configs`) loads (no missing or repeated value, every node has a class and a board file); node ids unique per bus, frames fit 8 bytes, fields fit their frame and type; no file name or text outside `firmware/`, `docs/plans`, `docs/test-reports` and the firmware skills names the part removed from the ROS side (`REMOVED_PART` in the script) | |
| `message_check` | a message of `rover_msgs` in use only grows against `origin/main`: fields and constants are added, none removed, renamed, retyped or reordered, and old constant values and field defaults stay. A deleted message has no user left; branches listed under `message_check.skip_branches` of `tools/config.yaml` skip it, `main` never | |
| `test_check` | the [required tests](../../../../test/skills/write/SKILL.md#required-tests) and markers that match folders | `test_check_allow.yaml` |
| `check_lfs_pointers` | real LFS files | |
| `check_file_size` | large files in LFS | |

An allow entry needs a reason in the pull request. `test_check` fails on a stale file entry.

## Blocking and report only

| Blocking | Report only |
|---|---|
| pre-commit hooks, ruff (v0.6.9) and `ruff format` as set in `ruff.toml`, the rule scripts, and through `report_lint.sh`: `ament_uncrustify`, `ament_cpplint`, `ament_lint_cmake`, `ament_xmllint`, shellcheck, actionlint | through `report_lint.sh`: extra ruff rules |

The C++ rules `ament_uncrustify` and `ament_cpplint` expect are in
[idioms](../../../../code/skills/principles/references/idioms.md#c). Report-only findings appear in the job summary and the step passes. Each becomes blocking once its findings are fixed,
by adding its title to `BLOCKING` in `report_lint.sh`. Run one with
`bash src/tests/tools/lint/report_lint.sh <python|cpp|manifests|shell|workflows>`.

## Runners

`run_layer.py` and `gtest.py` retry a failure once and list it. A package with tests in a layer that runs none of
them fails, and so does a C++ target without results.
