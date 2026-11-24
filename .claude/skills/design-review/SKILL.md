---
name: design-review
description: Review ROS 2 code against the rover_2027 design rules (SOLID, dependency direction, thin nodes, parameters in YAML, topic contract) and for real bugs, before or while porting a package. Use this whenever the user asks to review, audit, check, critique or "make this follow SOLID" for a package, node, controller or launch file, or wants to know what must change to fit the monorepo, even if they only say "is this code ok". Produces ranked findings with file and line, each marked as a clear fix or a question for the maintainer. Read-only, it does not edit code.
---

# design-review

Step 3 of porting. Judge the code against the monorepo's rules and look for defects, then hand back
a ranked list that the port step can act on. The rules and the ROS-specific checklist are in
`references/rules.md`. Read it before reviewing.

## Ground rules

- Review the fresh clone under `../sources/`, at the commit recorded in the package's
  `inventory.md`. If there is no inventory yet, run `port-inventory` first, because it finds the facts
  this review builds on.
- Write the report to `../porting/<package>/review.md`, local only. No source repo
  names, URLs or SHAs go into `rover_2027`.
- Read-only. Do not edit the source or the monorepo. The `port-package` step applies fixes.
- No tool or author credit lines. Prose uses commas and periods, no em dashes.

## Steps

1. Read `inventory.md` and `duplication.md` for the package if they exist, then `references/rules.md`.
2. Read the code in full, starting at the entry point node, then the logic it calls, then launch and
   config files. Do not review from the scan output alone, since it only points to places.
3. For each issue found, record:
   - **id**, **severity**: `blocker` (cannot build, wrong behavior, unsafe), `should-fix` (breaks a rule
     or will cause trouble), `nit` (style, naming)
   - **principle or rule** it breaks, as named in `rules.md`
   - **where**, as `path:line`
   - **what is wrong**, in one or two plain sentences, with the evidence
   - **fix**, concretely
   - **handling**: `auto` (a clear fix the port step applies without asking) or `ask` (a design change)
4. Apply the handling rule. the maintainer's instruction is: fix the clear things, ask only on design changes.
   - `auto`: formatting, dead code, unused imports and dependencies, hardcoded device or frame names
     moved to parameters with the same default, junk files, duplicated constants, missing tests that
     only need characterization, a bug whose correct behavior is unambiguous.
   - `ask`: moving or splitting a package, creating, renaming or changing a message or topic, changing
     what a controller computes, a different algorithm or library, changing a default that alters
     vehicle behavior, or a bug where the intended behavior is unclear.
5. **Write the report**: a short summary (what the package is like, the three issues that matter most),
   the findings table sorted by severity, then a list of `ask` items, each with a recommended answer and
   the alternative. Add a section "What is good here" with one or two lines, so the port keeps it.
6. **Report back** in a few lines: counts by severity, the `ask` questions, where the report is.

## Judgement calls

- Prefer a few findings that matter over many that do not. A style nit is not worth a line unless it
  hides a real problem, and the formatter fixes those anyway.
- Do not demand an abstraction for its own sake. Recommend an interface only when there are two
  implementations, or a test needs a fake. Over-abstraction is also a defect.
- Be honest about uncertainty. If you cannot tell whether behavior is a bug without hardware or a
  simulation run, mark it `ask` and say what test would settle it.
- Simulation-only code (worlds, test harnesses, measurement tools) is judged less strictly than code
  that will run on the rover, but it still must not be depended on by rover code.
