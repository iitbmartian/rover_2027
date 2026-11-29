---
name: port-package
description: Port a ROS 2 package from the cloned source code into the rover_2027 monorepo, restructured to follow its rules. Use this whenever the user says to port, bring in, move, migrate, import or add a package (rover_gazebo, rover_ekf, rover_slam, rover_nav2, rover_bringup, can_controller, luckfox_multicam, or any other), or to "make it fit the monorepo". Creates the package from the template, moves logic into pure libraries with thin nodes, moves constants to parameters, adds the contract file and tests, applies the clear fixes from the review and bug reports, sends vendored third-party code to deps, and commits locally. Asks only on design changes and shared areas.
---

# port-package

Steps 5 and 6 of porting. The result is a package in `src/` that does what
the old one did, minus its duplicates and defects, and follows `CONTRIBUTING.md` and
`CONTRIBUTING.md`. Read both before starting. `references` in the other skills describe the rules.

## Ground rules

- **Source is read-only** and comes from the fresh clone in `../sources/`. Never copy
  from an unreviewed checkout.
- **Nothing about the source goes into the monorepo.** No source repo names, URLs, SHAs, "ported from"
  comments, migration tables, or copied report text. The commit message describes the package, not its
  origin. The source commit lives only in the local `porting/<package>/` reports.
- **Do not copy junk.** Skip `.pyc`, build and log folders, the reports and `track.md` style notes,
  IDE files, and anything `inventory.md` marked as junk.
- **Upstream code stays out of `src/`.** Drivers and libraries become pinned entries in
  `deps/<vendor>.repos` (a tag or full SHA, never a branch). If the version cannot be determined from
  the vendored copy, ask. The exception is a copy that carries our own patch, such as
  `src/simulation/gz_ros2_control`. It sits in the group that uses it and its README says what the
  patch is and when to drop it.
- **Large binaries** (meshes, models, images) are tracked by Git LFS through `.gitattributes`. Check
  `git lfs ls-files` after staging them.
- **Ask only on design changes.** Ask before: changing a package boundary or splitting or merging
  packages, creating or changing messages or topics (use the `new-interface` skill), changing what code
  computes or a default that alters vehicle behavior, and any edit to the shared areas
  `src/interfaces/`, `docker/`, `deps/`, `.github/` and root docs. Everything else, decide and log it.
  Put questions in `porting/<package>/questions.md` with a recommendation, tell the maintainer, and continue with
  work that does not depend on the answer.
- Commit locally with the configured identity, no tool or author credit lines, and do not push without
  the maintainer's approval. Small ports go straight on `main`, no branch per package.
- Prose and comments use commas and periods, no em dashes. One-line comments say why.

## Steps

1. **Check the inputs.** Look for `inventory.md`, `duplication.md`, `review.md`, `bugs.md` and
   `characterization.md` in `porting/<package>/`. For any that is missing, run its skill first
   (`port-inventory`, `duplication-scan`, `design-review`, `bug-hunt`, `characterize`). A port without
   characterization tests is only allowed for packages with no logic (pure description or config), and
   then say so.
2. **Settle the design in a short note** at `porting/<package>/design.md`, following the
   `ros2-structure` skill: target group and name, which
   logic becomes which pure class, what the node wraps, parameters, topics and their contract entries,
   which messages are used from `rover_msgs`, which shared code moves to `src/interfaces`, what goes to
   `deps/`. If any item is a design change as defined above, ask now.
3. **Scaffold.**
   `python3 .claude/tools/new_package.py <group> <name> --type python|cpp|interface --desc "<one line>"`
   The template gives `package.xml`, setup, README, a passing test, a launch file and a contract file,
   and removes the placeholder `COLCON_IGNORE`. For packages that are mostly assets and launch files
   (robot description, worlds, bringup) use `--type cpp` and install the extra directories in
   `CMakeLists.txt`. Delete the example test and logic once real ones exist.
4. **Move the logic, restructured.**
   - Plain classes with no `rclpy` or `rclcpp` import hold the computation. Dependencies come in through
     the constructor, as small interfaces only when there are two implementations or a test needs a fake.
   - The node is a thin wrapper: create endpoints with relative topic names, read parameters, call the
     logic, publish.
   - One extraction per duplicate decision in `duplication.md`, to `src/interfaces` when two or more
     packages use it.
   - Constants that are wheel order, CAN ids or frame names come from the shared library or parameters.
5. **Config and launch.** Parameters in a YAML file with the same defaults as the old code, unless a
   decision says otherwise. Device paths, interface names, frame names and limits are parameters.
   Launch files take the config path and use remaps, never absolute topic names.
6. **Contract.** Fill `contract.yaml` in the package folder with every topic, service and action: name, type, frame,
   QoS, rate. Mark it `active`.
7. **Tests.** Move the permanent tests from characterization into the package's suite,
   `src/tests/rover_tests/<package>_tests/`, using the helpers in
   `rover_test_utils`. Add the package to the `test_depend` lines of `src/tests/rover_tests/package.xml`. Mark each file with its layer (`unit`, `ros`, `rostest`, `sim`). A package with a
   `contract.yaml` needs a test that calls `contract_problems`, one with launch files a launch test, one
   with a parameter file a test that calls `unknown_parameters`. `python3 .claude/tools/test_check.py`
   enforces this. Port old tests that still make sense. Do not port lint-only boilerplate.
8. **Apply the fixes.** Take every `auto` item from `review.md` and every confirmed `auto` bug from
   `bugs.md`. For bugs use the `bug-fix` steps: failing test first, smallest fix, normal behavior
   unchanged. Record each applied item in the `design.md` log. Leave `ask` items open and listed.
9. **Docs.** Fill the package README (scope, topics, parameters, how to run, how to test, what is
   untested on hardware). Update the package row in the root README.
10. **Verify** with the `port-verify` skill. Do not commit before its table passes, or you have a
    written reason for each item that does not.
11. **Commit locally:** one commit for the package. Subject: `Add <name> package`, then a few lines on
    what it does and what was fixed or extracted. Report back: package, checks, questions, hashes
    waiting for a push.

## Judgement calls

- Behavior first. If restructuring and preserving behavior conflict, preserve behavior, record the
  tension, and ask.
- Simulation-only helpers (measurement tools, test harnesses) go in `src/tests/rover_tests`, not in
  the runtime path, and nothing on the rover depends on them.
- Prefer a smaller faithful port plus a list of follow-ups over a larger port with hidden redesign.
- If the old package does several unrelated jobs, say so and propose the split as a question instead of
  splitting silently.
- Re-check every claim in the README against the code you ported. Do not copy text that has gone stale.
