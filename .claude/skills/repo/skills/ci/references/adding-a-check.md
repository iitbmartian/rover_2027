# Adding a check

1. Pick the stage: static checks go in `1 lint`, tests in the layer they need.
2. Write `src/tests/tools/tests/test_<script>.py` first: a passing tree and one failing tree per rule, built with
   `tree.py` in that folder. See it fail.
3. Write the script in `src/tests/tools/lint/`, or the runner change in `src/tests/tools/run/`.
4. Run it on the repository. Existing findings go into an allow file with reasons, or the check starts report only
   in `report_lint.sh`.
5. Register a rule script under `check.rules` in [tools/config.yaml](../../../../../../tools/config.yaml). A new
   workflow step follows the [names](stages.md#names).
6. Update [src/tests/README.md](../../../../../../src/tests/README.md) and [rule-scripts.md](rule-scripts.md).

```bash
python3 -m pytest src/tests/tools/tests
rover check --rules
```

A change to selection (`affected.py`) or to the gate (`gate.py`) gets a test case for each rule it touches in
[targeted.md](targeted.md).
