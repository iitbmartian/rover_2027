# port skills

Bringing existing code into the repository. `repo:start` is the first stop and lists the full route.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [port:inventory](#portinventory) | [SKILL.md](skills/inventory/SKILL.md) |
| [port:duplication-scan](#portduplication-scan) | [SKILL.md](skills/duplication-scan/SKILL.md) |
| [port:package](#portpackage) | [SKILL.md](skills/package/SKILL.md) |
| [port:verify](#portverify) | [SKILL.md](skills/verify/SKILL.md) |

## port:inventory

Builds a factual picture of an old package as it is today.

**When:** The first analysis step of a port, or "look at" old code.

**Steps**

1. Ask the porting questions.
2. Clone into `../sources/` and note the branch and commit.
3. Run the scanner, then open the files and confirm each lead.
4. Map the messages and write the report.

**The person:** Answers the polls and the design questions.

**Outputs:** `../porting/<package>/inventory.md` and `../porting/interfaces/message_map.md`.

| File | Open it |
|---|---|
| [scan_package.py](skills/inventory/scripts/scan_package.py) | for a first list of dependencies, topics, parameters and hardcoded values |

## port:duplication-scan

Finds copies across old sources and this repository, so each gets a decision before the port.

**When:** Before porting packages that share code, or merging packages.

**Steps**

1. Set the scope: one package, a group, or old sources against `src`.
2. Run `find_duplicates.py` from `code:principles`.
3. Read both sides of each finding and class it.
4. Recommend a decision, or ask where behaviour differs.

**The person:** Decides between copies that behave differently, in the port plan.

**Outputs:** `../porting/<package or group>/duplication.md`.

| File | Open it |
|---|---|
| [classes.md](skills/duplication-scan/references/classes.md) | when classing a finding |
| [find_duplicates.py](../code/skills/principles/scripts/find_duplicates.py) | to run the scan |

## port:package

Writes the approved port: same behaviour as the old package, plus the approved changes.

**When:** A plan in `docs/porting/<package>.md` is approved.

**Steps**

1. Confirm the porting questions and the approval.
2. Scaffold with `rover create`.
3. Move the logic into plain classes with thin nodes and parameters.
4. Add `contract.yaml`, tests and the listed bug fixes.
5. Write the README, verify, review and fill the plan's Result.

**The person:** Approves the plan and each new item, and asks for commits and pushes.

**Outputs:** The package in `src/`, its tests and README, and a filled Result section.

| File | Open it |
|---|---|
| [source-rules.md](skills/package/references/source-rules.md) | when copying files from the old source |

## port:verify

Signs off a ported package: checks, old against new, a headless launch, leaks and hardware gaps.

**When:** "Is the port done". Other changes use `execute:verify`.

**Steps**

1. Run `execute:verify`, then the package script.
2. Compare against the golden recordings: zero unexplained differences.
3. Launch headless and check nodes, topics and parameters.
4. Search for old source names, credit lines, secrets and junk.
5. Write the results.

**The person:** Runs everything that needs the rover or real sensors.

**Outputs:** `../porting/<package>/verify.md`, the plan's Result section and a pass or fail report.

| File | Open it |
|---|---|
| [verify_package.sh](skills/verify/scripts/verify_package.sh) | on Ubuntu, to check, build and test the package and its dependents |
