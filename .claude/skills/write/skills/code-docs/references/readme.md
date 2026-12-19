# Package README

A package README guides a person who runs, calls or debugs the package. Theory, design and the reasons behind it go
in a page under `docs/`, explained step by step. The README links to that page and the page links back, so each
fact has one home ([write:content](../../content/SKILL.md#r6-give-each-fact-one-home)). Length: 30 to 100 lines
([depth table](../../content/SKILL.md#depth-pick-the-content-type-first)), and detail beyond that goes to `docs/`.

## Sections, in this order

| Section | Holds |
|---|---|
| Usage | the commands to launch, run and call the package, each with one line of instruction |
| What all | every node, topic, service, action and parameter group with its type and one line, in tables |
| Debugging | how to see what the package is doing, and the fix for each common fault |
| Where things are | the table of [folders.md](../../../../../../docs/structure/folders.md#where-things-are) |
| Tests | the command that runs the suites, and what each proves |

More sections are allowed where they help, such as hazards or hardware needs. The five above keep their order.

## Example outline

```markdown
# rover_can_bus

One line: what the package is and what it talks to.

## Usage

    ros2 launch rover_can_bus can.launch.py          # starts the driver, manager and supervisor of every bus
    ros2 param set <bus node> command_timeout 0.2   # changes a live value while the bus runs

## What all

| Node | Topics | Services | Parameters |
|---|---|---|---|

## Debugging

| Symptom | Look at |
|---|---|

## Where things are
## Tests
```

The theory behind a node, such as why a restart waits `restart_delay`, sits in `docs/` and the README links to it.
