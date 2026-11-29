---
name: new-interface
description: Create, migrate or change ROS 2 messages, services and actions in the rover_msgs package of rover_2027. Use this whenever the user wants to add or bring over a message, service or action, merge duplicate message definitions, rename or change a message, decide what a topic should carry, or fix mismatched interface definitions between packages (for example DriveCommand defined twice, per-wheel message variants, imported messages that no file defines), even if they only say "we need a topic for X". Maps old definitions to one clean set, applies the append-only and naming rules, lints the files, builds them and updates the contract. Asks before any change that alters meaning, since interfaces are a shared area.
---

# new-interface

All messages, services and actions live in one package, `rover_msgs`, at
`src/interfaces/rover_msgs/`. Every other package depends only on it, so
a careless change breaks everything at once. This skill keeps the set small, consistent and stable.

## Ground rules

- **Shared area.** `src/interfaces/` affects everyone. Show the maintainer the proposed definitions and the old to
  new map and get approval before committing them, and say in the commit message that a shared area
  changed. Pushing needs approval too.
- **Append-only inside a release.** Add fields at the end, never reorder, retype or remove. A breaking
  change is a new message name, with the old one kept for a deprecation period and marked in its
  comment. Pre-release (before the first tag) changes are allowed, but still need approval.
- **Nothing about the source leaks.** The map from old names to new names stays local, in
  `../porting/interfaces/message_map.md`. Do not write old package names, repo names or
  URLs into the monorepo, including in message comments.
- Source definitions come from the fresh clones under `../sources/`, read-only.
- No tool or author credit lines. Prose uses commas and periods, no em dashes.

## Rules for the definitions

- One message per file. Names are CamelCase nouns: `DriveCommand`, `WheelState`, `ArmJointState`.
  Fields are snake_case. Group related messages with a prefix, such as `Can*`, `Arm*`, `Cam*`.
- A leading comment says what it is for and who publishes it. Every physical field says its unit and its
  sign convention in a trailing comment (`# rad, positive counterclockwise`).
- State and telemetry messages carry `std_msgs/Header header`. Commands carry a header too when stale
  commands matter, so a consumer can ignore old ones.
- Prefer standard types (`geometry_msgs`, `sensor_msgs`, `builtin_interfaces`) when they fit. Define
  your own only for what they cannot say.
- Interface segregation: separate command, state and diagnostic. Avoid fields most readers ignore, and
  messages over about 15 fields.
- Per-wheel variants (`...FL`, `...FR`, `...BL`, `...BR`) usually mean one message with a wheel index or
  an array of four, plus a shared constant for wheel order. Merging is a design change, so ask.
- Services are for quick queries or changes of mode, actions are for goals that take time and report
  progress, topics are for streams.

## Steps

1. **Collect the old definitions.** Find every `.msg`, `.srv` and `.action` in the source clones, and
   every place code imports an interface (`from X.msg import ...`, `#include <X/msg/...>`). Include
   names that code imports but no file defines. List who publishes and who subscribes each one.
2. **Compare.** Group duplicates, near-duplicates (same meaning, different fields or names) and
   unused ones. For near-duplicates, write the field-by-field difference.
3. **Propose the target set** in `porting/interfaces/message_map.md`: a table of old name, new name,
   change (kept, renamed, merged, split, dropped, newly defined), field differences, and the code that
   must be updated. Add the drafted `.msg` text for every new file. Mark each row `clear` (identical
   meaning, only renamed or commented) or `question` (anything that alters meaning, merges different
   messages, drops a field in use, or defines a missing message by guessing). Every row goes to the
   person for approval (during a port, in the plan), each question with a recommendation and the
   alternative.
4. **After approval, create the files.** If `rover_msgs` does not exist yet:
   `python3 .claude/tools/new_package.py interfaces rover_msgs --type interface --desc "..."` and delete
   `msg/Example.msg` once a real message exists. Otherwise just add files, the CMake file picks them up
   by glob, so two people adding messages never conflict.
5. **Lint:** `python3 -I .claude/skills/new-interface/scripts/lint_msgs.py src/interfaces`
   Fix every error and read every warning. It checks names, comments, units on physical fields, headers
   on state messages and message width.
6. **Build and check.** `colcon build --packages-select rover_msgs`, then
   `ros2 interface show rover_msgs/msg/<Name>` for each. Add a small `pytest` that imports each message,
   builds an instance with defaults and checks field names and types, so an accidental change fails CI.
   Run `pre-commit`, `.claude/tools/dep_lint.py`, `.claude/tools/contract_check.py` and `.claude/tools/test_check.py`.
7. **Update the users.** Packages being ported use the new names. Update the `contract.yaml` next to the package
   types. Record in the map which package has been updated.
8. **Commit locally** with a subject like `Add <Names> to rover_msgs`, a few lines on why, and the note
   that `src/interfaces/` changed. Report back with the table of `question` rows still open.

## Judgement calls

- If old code imports a message that no file defines, do not guess its fields from one use. Find all uses,
  infer the fields they need, propose them, and mark it `question`.
- Fewer, well-named messages beat many near-copies, but only merge when the meaning is truly the same.
- Think about the consumer. If the same two fields always travel together, make them one message. If
  readers need to ignore half of it, split it.
- Never change a published field's meaning without changing its name. Silent meaning changes are the
  worst kind of break, since everything still compiles.
