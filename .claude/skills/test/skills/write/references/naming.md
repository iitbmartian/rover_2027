# Test names

New files follow this. A test name reads as a sentence.

| Thing | Pattern | Example |
|---|---|---|
| suite folder | `src/tests/<layer>/<group>/<package>/` | `src/tests/unit/hardware/can_bus/rover_can_bus/` |
| unit or node test file | `test_<subject>.py`, `test_<subject>.cpp` | `test_brake_latch.py` |
| launch, contract, parameter test | `test_<what>_launch.py`, `test_contract.py`, `test_parameters.py` | `test_can_launch.py` |
| Python test | `test_<subject>_<condition>_<result>` | `test_latch_after_restart_stays_stopped` |
| gtest | `TEST(<Class>, <ConditionResult>)` | `TEST(CommandGuard, StaleCommandGivesZero)` |
| gtest CMake target | `<package>_<file>` in `unit/`, `<package>_ros2_<file>` in `ros2/` | `rover_can_bus_test_codec` |
| rule script test | `test_<script>.py` in `src/tests/tools/tests/` | `test_dep_lint.py` |
| test double | `Fake<Thing>` | `FakeBus` |
| marker | `unit`, `ros`, `rostest` or `sim`, one per file | `pytestmark = pytest.mark.unit` |
