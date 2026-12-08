---
name: flowchart
description: >-
  Draws readable Mermaid diagrams: flowchart, decision tree, state machine, sequence, ROS node graph. Use for
  "draw", "diagram" or "visualise this flow" in docs, reports or PR text; SVG for slides and papers.
---

# Diagrams for rover_2027

The [write:content](../content/SKILL.md) skill sets the wording of labels and of the text around the diagram.

**Format:** Mermaid in a Markdown fence, which GitHub renders and reviewers can diff. Make an SVG, PDF or PNG
file when the person asks for one, or for slides and papers: [references/svg.md](references/svg.md).

## Steps

1. Write the one question the diagram answers. Straight steps read better as a
   numbered list and parallel facts as a table: use that and stop.
2. Pick the type from the table below.
3. Collect nodes and edges from the code, config or a run (`contract.yaml`, workflow files,
   `ros2 node info`). Ask the person when a branch is unknown.
4. Start from [references/templates.md](references/templates.md). Read
   [references/mermaid.md](references/mermaid.md) for shapes, quoting and what GitHub renders.
5. Apply the layout rules, then check the render.

## Type

| The reader asks | Type |
|---|---|
| What happens, and where does it branch? | `flowchart TD` |
| What do I check next? | decision tree, `flowchart TD`, an action at every leaf |
| What state is it in, and what changes it? | `stateDiagram-v2` |
| Who sends what, in which order? (service, action, protocol) | `sequenceDiagram` |
| Which nodes share which topics? | `flowchart LR` node graph |
| What contains what? | `flowchart TD` tree, or a `text` tree for folders |
| What runs before what? (CI, boot, build) | `flowchart LR` |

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
| Shapes | one meaning per shape; add a line of legend when the meaning is local, as in a node graph |
| Colour | optional emphasis; shape or label carries the meaning |
| Lines | reorder declarations to reduce crossings; repeat a shared end node when that removes long edges |
| Context | a sentence before the diagram says what it shows; `accTitle` inside it |

Flowchart symbols follow the common core of
[ISO 5807](https://www.iso.org/standard/11955.html): rounded terminator, rectangle process, diamond decision,
slanted data, double-sided rectangle for a process detailed elsewhere. State, sequence and node graphs keep
their own conventions.

A diagram of a safety behaviour (e-stop, arming, timeouts) is traced edge by edge against the code, and names
whether it covers software, hardware or both.

## Check

```bash
python3 .claude/skills/write/skills/flowchart/scripts/render_check.py FILE.md --png --out <scratch folder>
python3 .claude/skills/write/skills/flowchart/scripts/render_check.py - < pr-body.md
```

It renders each diagram, reports parse errors with the file line and lists GitHub leads. It needs mermaid-cli.
Install it outside the repository (Node 22 or newer) and keep `node_modules` out of git:

```bash
PUPPETEER_SKIP_DOWNLOAD=1 npm install --prefix ~/.cache/mermaid-cli @mermaid-js/mermaid-cli
```

`PUPPETEER_SKIP_DOWNLOAD` suits a machine with Chrome, Chromium or Edge. Leave it out to download a browser.

Then open the PNG files and look: a diagram can parse and still read badly.

When mermaid-cli is unavailable, paste into [mermaid.live](https://mermaid.live) (public text only) or check by
hand, and report the diagram as unrendered:

1. The first line names the type.
2. Every `subgraph`, `alt`, `opt`, `loop` and `par` has its `end`.
3. Labels with punctuation are quoted, and ids are single words.
4. Comments sit on their own lines.
5. Every decision exit has a label.
