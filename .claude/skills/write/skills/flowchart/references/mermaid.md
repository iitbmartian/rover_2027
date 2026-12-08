# Mermaid syntax and GitHub traps

Checked against the official [flowchart](https://mermaid.js.org/syntax/flowchart.html),
[sequence](https://mermaid.js.org/syntax/sequenceDiagram.html),
[state](https://mermaid.js.org/syntax/stateDiagram.html) and
[accessibility](https://mermaid.js.org/config/accessibility.html) pages and with mermaid-cli renders.

## Flowchart syntax

| Meaning | Write |
|---|---|
| direction | `flowchart TD` (top down) or `flowchart LR` (left to right) |
| terminator (start, end) | `a([Start])` |
| process | `a[Read frame]` |
| decision | `a{Valid?}` |
| input or output | `a[/Speed command/]` |
| predefined process (detailed elsewhere) | `a[[Home the arm]]` |
| stored data | `a[(Bag file)]` |
| preparation or gate | `a{{All checks pass}}` |
| ROS node | `a(estop)` |
| arrow, labelled arrow | `a --> b`, `a -->\|yes\| b` |
| dotted, thick | `a -.-> b`, `a ==> b` |
| group | `subgraph drive [Drive stack]` then lines, then `end` |

## Traps

| Symptom or input | Fix |
|---|---|
| `( )`, `[ ]`, `{ }`, `:` or other punctuation in a label | quote it: `a["f(x) at 2 m/s"]`, `-->\|"x > 0"\|` |
| a literal `"` or `#` inside a label | `#quot;` and `#35;` |
| line break | `<br/>` inside a quoted label |
| a node or word spelled `end` | write `End` or quote it: `a["end"]` |
| link followed by `o` or `x`, as in `a---oscar` | add a space, or the letter becomes an arrowhead shape |
| node id with a space | one-word id plus label: `my_node[My node]` |
| label starting with `/` | quote it, because `[/` opens the slanted shape |
| comment after a statement | put `%%` comments on their own line |
| `;` in sequence message text | `#59;`, because `;` ends the statement |
| `end` in sequence message or note text | wrap it: `(end)` |
| state name with a space or hyphen | `state "E-stop on" as estop_on`, then use `estop_on` |
| transition between inner states of two composite states | link the composite states |
| `classDef` on `[*]` or composite states | style plain states only |
| `direction` inside a subgraph is ignored | it applies only while the subgraph's nodes link inside it |

Subgraphs take an id and a title (`subgraph id [Title]`). Link to the id. Nest at most one level.

Sequence diagrams: `->>` call, `-->>` reply, `--)` asynchronous message. Blocks are `alt`/`else`, `opt`, `loop`,
`par`/`and` and `break`, each closed by `end`.

## Accessibility and colour

Add `accTitle:` (one line) and `accDescr:` to each diagram. Give meaning by shape, label or line style, then add
colour if it helps. GitHub switches theme with the reader, so the default theme is the safe one. A class that
changes only the outline stays readable in light and dark:

```mermaid
flowchart TD
    accTitle: Marking a hazardous step
    a[Check the area is clear] --> b[Hazard: motors move]:::hazard
    classDef hazard stroke-width:4px,stroke-dasharray:6 3
```

## What GitHub renders

GitHub renders `mermaid` fences in Markdown files, issues, pull requests, discussions and wikis
([GitHub docs](https://docs.github.com/en/get-started/writing-on-github/working-with-advanced-formatting/creating-diagrams)).
It runs its own Mermaid version, which can lag the latest release. A fence holding only `info` prints it.

Keep to long-standing syntax. These render locally and can fail or look wrong on GitHub (from issue reports,
unverified here):

| Feature | Use |
|---|---|
| ELK layout | the default layout |
| `click` actions and tooltips | a Markdown link under the diagram |
| icon fonts (`fa:`) and custom icons | words |
| fixed themes and light `fill` colours | default theme, outline styles |
| newest syntax such as `A@{ shape: ... }` | the bracket shapes above |

Open the file or the PR preview on GitHub as the last check: that is the renderer the reader sees. Some other
viewers (editors, mobile apps, package indexes) show the source text, so state the key point in the prose too.
