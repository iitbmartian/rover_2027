# repo skills

The first stop for new work and ports, the upkeep of dependencies and CI, and the saving of lessons.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [repo:start](#repostart) | [SKILL.md](skills/start/SKILL.md) |
| [repo:dependencies](#repodependencies) | [SKILL.md](skills/dependencies/SKILL.md) |
| [repo:learn](#repolearn) | [SKILL.md](skills/learn/SKILL.md) |
| [repo:ci](#repoci) | [SKILL.md](skills/ci/SKILL.md) |

## repo:start

Sets the route for new work or a port, and keeps each name and claim traceable to a file or a run.

**When:** Before creating or porting anything. A small fix and a question about the code go straight ahead.

**Steps**

1. Read `docs/structure` and the packages involved: README, interfaces, config, launch files and tests.
2. Confirm every name from a file, and label a name still to be created as new.
3. Ask about each unknown in a chat poll.
4. Choose the new work route or the porting route, and follow it to the end.

**The person:** States the problem and answers the polls.

**Outputs:** A chosen route, names with their paths, and a report that names the command behind each "passed".

| File | Open it |
|---|---|
| [loop.md](skills/start/references/loop.md) | to see the whole loop, the other entries and the three round limit |
| [new-work.md](skills/start/references/new-work.md) | for a feature, node, package, interface or firmware that is new here |
| [porting.md](skills/start/references/porting.md) | for code that exists elsewhere and comes into this repository |
| [questions.md](skills/start/references/questions.md) | before asking, for the topics each route always covers |
| [windows.md](skills/start/references/windows.md) | when running a skill's commands on Windows |

## repo:dependencies

Adds or updates a dependency: `package.xml` and rosdep keys, apt, pip, source in `deps/`, the Docker image and
`tools/rover setup`.

**When:** Something needed by code, a test, a launch file or a tool is missing, or a pinned version moves.

**Steps**

1. Pick the home: `package.xml`, `deps/*.repos`, `tools/config.yaml`, `docker/Dockerfile.ci` or the pre-commit config.
2. Prefer a released apt package through a rosdep key, then a pip key, then pinned source.
3. Add the narrowest tag, then run `tools/rover setup` and build what uses it.
4. Move one pin per change and read its release notes.

**The person:** Is asked before a pip-only library is added.

**Outputs:** The dependency declared in one home, passing setup, build, check and test, and shared areas named for
the pull request.

## repo:learn

Writes a team lesson into the one skill, doc or script that owns the subject.

**When:** A correction, a better design from a person, a repeated review comment, a missed rule, or the end of a
task.

**Steps**

1. For a suggested change, make it in the work at hand first, then ask whether to update the skill.
2. Test the lesson: general, new to the files, and checked.
3. Poll with the exact file, the exact line and the reason.
4. Edit only what was shown, run the wording check, and update the index for a new skill or reference.

**The person:** Approves each rule change, and picks a side when it conflicts with an existing rule.

**Outputs:** One standing rule in its home, ready for a normal pull request.

## repo:ci

Explains and changes the CI pipeline.

**When:** A failed or skipped run, a workflow change, or a new repository check.

**Steps**

1. Read `ci.yml` and the reference for the question.
2. Read a failed run with `gh`, and reproduce its job locally.
3. For a new check, write its failing tree first.

**The person:** Changes repository settings and branch rules.

**Outputs:** The cause of a run's result, or a check with its tests.

| File | Open it |
|---|---|
| [stages.md](skills/ci/references/stages.md) | for jobs, steps, artifacts and names |
| [targeted.md](skills/ci/references/targeted.md) | for what a change selects, and the gate |
| [rule-scripts.md](skills/ci/references/rule-scripts.md) | for the rules, allow files and report-only lint |
| [failures.md](skills/ci/references/failures.md) | to read and reproduce a failed run |
| [adding-a-check.md](skills/ci/references/adding-a-check.md) | to add or change a check |
