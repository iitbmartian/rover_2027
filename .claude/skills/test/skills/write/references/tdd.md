# Test first

| Step | Do | Proof |
|---|---|---|
| list | behaviour and edge cases, in the plan's test table | the table |
| red | write one test and run it | the failing line, for the expected reason |
| green | the smallest code that passes | the passing count |
| tidy | rename, split, remove copies | the same tests still pass |

- A test that passes before the code exists checks the wrong thing: correct it.
- An import error or a missing file is a weak red. Add the empty class or method, then see the assertion fail.
- CI sees the final tree alone, so show the red output in your report and in the pull request.
- To prove red after the fact, run the test with the source change taken out
  (`in_jazzy.py run --base <tree> --without <files>`, see
  [execute:verify](../../../../execute/skills/verify/SKILL.md)).

## Bugs and new edge cases

1. Write the test that reproduces it and see it fail.
2. Fix the code.
3. Keep the test. Name it for the behaviour.

This applies to a case found during review, a field test or a flaky run too.

## Dependency and rule checks

A rule script is code, so it gets tests first: a small tree that passes, and one failing tree per rule, built in a
temporary folder (`src/tests/tools/tests/tree.py`). See
[adding a check](../../../../repo/skills/ci/references/adding-a-check.md).

## Keep tests strict

An existing test changes only when the test itself was wrong, and the report says why.
