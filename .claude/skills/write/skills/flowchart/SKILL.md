---
name: flowchart
description: >-
  Draws coloured SVG flowcharts for READMEs and docs, and Mermaid for PR text. Use for "draw", "diagram" or
  "visualise this flow": flowchart, decision tree, pipeline, state machine, sequence, ROS node graph.
---

# Diagrams for rover_2027

The [write:content](../content/SKILL.md) skill sets the wording of labels and of the text around the diagram.

| Where the diagram goes | Format |
|---|---|
| README, docs page, report, slides | coloured `.svg` committed beside the page, drawn from its `*.flow.yaml` source |
| PR, issue or review text | Mermaid fence: GitHub draws it there, and an image file would need a pushed URL |
| sequence diagram, anywhere | Mermaid fence: `draw.py` draws boxes and arrows |

## Steps

1. Write the one question the diagram answers. Straight steps read better as a
   numbered list and parallel facts as a table: use that, unless the page already shows its flows as diagrams.
2. Pick the type from the table below.
3. Collect nodes and edges from the code, config or a run (`contract.yaml`, workflow files,
   `ros2 node info`). Ask the person when a branch is unknown.
4. For SVG, write `diagrams/<name>.flow.yaml` beside the page: [references/svg.md](references/svg.md). For Mermaid,
   start from [references/templates.md](references/templates.md) and read [references/mermaid.md](references/mermaid.md).
5. Draw, then look at the picture and fix what reads badly.
6. In the page, give the image alt text, and say the same facts in a sentence or table next to it.

## Type

| The reader asks | Type |
|---|---|
| What happens, and where does it branch? | flowchart, top down |
| What do I check next? | decision tree, left to right, an action at every leaf |
| What state is it in, and what changes it? | state boxes with labelled arrows, `stateDiagram-v2` in Mermaid |
| Who sends what, in which order? (service, action, protocol) | `sequenceDiagram` |
| Which nodes share which topics? | node graph, left to right |
| What contains what? | tree, or a `text` tree for folders |
| What runs before what? (CI, boot, build) | job or step graph |

## Readability rules

| Topic | Rule |
|---|---|
| Size | up to 15 nodes or 6 sequence participants; past 20 nodes, split |
| Split | one overview, then one diagram per box that needs detail, with the same names in both |
| Cut | logging, getters, retries and setup that leave the answer unchanged; say in prose what is left out |
| Direction | one per diagram, top down or left to right; only loops point back |
| Start and end | one entry, and every path reaches an end or a named state |
| Process label | verb and object, about 6 words: `Validate frame` |
| Decision label | a question; every exit labelled (`yes`, `no`, or the values), covering all cases |
| Names | the exact node, topic, state and parameter names, the same everywhere |
| Shapes | one meaning per shape; words in the box say what it is, so the chart carries no legend |
| Colour | SVG: the kinds of [palette.yaml](palette.yaml), one meaning each, with shape, icon or words too |
| Page width | at most 860 px wide, text 13 px or larger, so GitHub shows it at full size |
| Lines | reorder declarations to reduce crossings; repeat a shared end node when that removes long edges |
| Context | alt text and a text equivalent; `accTitle` inside a Mermaid diagram |

Flowchart symbols follow the common core of
[ISO 5807](https://www.iso.org/standard/11955.html): rounded terminator, rectangle process, diamond decision,
slanted data, double-sided rectangle for a process detailed elsewhere. State, sequence and node graphs keep
their own conventions.

A diagram of a safety behaviour (e-stop, stale feedback, timeouts) is traced edge by edge against the code, and names
whether it covers software, hardware or both.

## Check

```bash
python3 .claude/skills/write/skills/flowchart/scripts/draw.py --png <scratch folder>   # draw every source
python3 .claude/skills/write/skills/flowchart/scripts/draw.py --check                  # SVG files match sources
```

Open every PNG and look for overlaps, clipped words, crossing lines and small labels. The script reports the
geometry it can measure, and the eye judges the rest. Mermaid fences are checked with
[render_check.py](references/mermaid.md#check).
