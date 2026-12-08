---
name: start
description: >-
  First stop and route before creating or porting anything: "add a node", "port X", "copy this over". Then
  port:inventory reads old code and port:package writes the port.
argument-hint: "[what to create or port]"
---

# Start here

Run this before creating or porting anything. It keeps the code modular and each claim traceable to a file or a
run.

A small fix, as [plan:work](../../../plan/skills/work/SKILL.md#when-to-plan) defines it, and a question about the
code go straight ahead.

## Why modular

| Rule | What it gives |
|---|---|
| one job per package | a person finds the home of a feature, and changes it alone |
| dependencies point one way | a package builds and tests on its own, ahead of the packages that use it |
| a node sits beside its logic | the logic is tested as plain code, and both are found together |

[docs/structure](../../../../../docs/structure/README.md) says how this repository applies these rules.

## Read the map

1. Read [docs/structure](../../../../../docs/structure/README.md) and the pages it lists for the question in hand.
2. Read the packages involved: README, interfaces, config, launch files and tests.

## Stay factual

- Confirm every package, file, topic, message and parameter name by a search or by reading a file before using it.
  Give the path with the name.
- Label a name that is still to be created as new.
- Ask the person about each unknown in a chat poll (`AskUserQuestion`). The item stays open until they answer.
- Report a check as passed only after running it. List the rest as not run, with what it needs.

## Documentation first

Before working on firmware, a device, a library, a tool or any unfamiliar part:

1. Get its proper documentation: the datasheet, reference manual, API docs or source of the version in use, from
   the maker or the project itself.
2. Confirm the exact part, version and wiring from the repository, a label or the person. Ask about what the
   documents leave open, and start once it is known.
3. Capture what was learned where the next person finds it: general knowledge as a skill or a reference under
   `.claude/skills/` with its source links, facts about this rover under `docs/`. Offer this through
   [repo:learn](../learn/SKILL.md).

A value or behaviour recalled from memory counts as unknown until a document or a run confirms it.

## Choose your route

| The work | Follow |
|---|---|
| something that is new here: feature, node, package, interface, firmware | [references/new-work.md](references/new-work.md) |
| code that exists elsewhere and comes into this repository | [references/porting.md](references/porting.md) |

Work that holds both follows the porting route, and its new parts go through the new work steps inside the same
plan. Both routes ask the questions in [references/questions.md](references/questions.md).

[references/loop.md](references/loop.md) shows the whole loop, from the request to the lesson learned.

## Check before reporting done

1. Every step of the route is done, or named as open with its reason.
2. Each name in the report has its path.
3. Each "passed" names the command that was run.
