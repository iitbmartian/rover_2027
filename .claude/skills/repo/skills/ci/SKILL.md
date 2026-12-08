---
name: ci
description: >-
  How CI works here: stages, selection, gate, rule scripts, failed runs. Use for "why did CI fail or skip", to
  change a workflow or add a check. Running checks on a tree: execute:verify.
---

# CI

The workflow is [ci.yml](../../../../../.github/workflows/ci.yml). It is the source of truth: read it before
changing anything, and update these pages and the team's [CI documentation](../../../../../docs/ci/README.md) in the
same change.

## Shape

```text
0 scope -> 1 lint -> 2 unit     -+
                  -> 3 ros2      +-> gate
                  -> 3 firmware -+
```

It runs on every pull request, on a push to `main`, weekly on Monday at 01:30 IST ("Weekly full test of main") and on demand ("Manual full test").
`gate` is the one check to require: it always reports.

The test jobs run in the dependency image `ghcr.io/<repository>/ci:<input hash>` from
[docker/Dockerfile.ci](../../../../../docker/Dockerfile.ci). `0 scope` picks it with `docker/ci_image.py choose`, and
falls back to `ros:jazzy-ros-base` plus setup when the hash is unpublished, as on a pull request that changes
`docker/`, `deps/`, a `package.xml` or `tools/config.yaml`. Locally `in_jazzy.py setup` builds the same image as
`rover-jazzy:<input hash>`. A run that always shows `kind=base` while main is unchanged means the ghcr package is
still private: a person makes it public in its package settings. Details: [docs/ci](../../../../../docs/ci/README.md#the-dependency-image).

## Where to read

| For | Read |
|---|---|
| jobs, steps, names | [stages.md](references/stages.md) |
| what a change selects, and the gate | [targeted.md](references/targeted.md) |
| the rule scripts and report-only lint | [rule-scripts.md](references/rule-scripts.md) |
| a failed run, and reproducing it | [failures.md](references/failures.md) |
| adding or changing a check | [adding-a-check.md](references/adding-a-check.md) |

## Rules

- A change under `.github`, `tools` or `src/tests/tools` affects everyone: say so in the pull request.
- A check gets its failing test before its code ([test:write](../../../test/skills/write/SKILL.md)).
- A CI change is big: local test runs go in a [test report](../../../git/skills/pull-request/SKILL.md#test-report).
- Fix the cause of a red run. Skipping or weakening a check is the person's decision.
- A person changes repository settings and branch rules.

## Check

1. Names and commands you report appear in `ci.yml` or the script.
2. A changed script has its tests green: `python3 -m pytest src/tests/tools/tests`.
