# Coloured SVG diagrams

[scripts/draw.py](../scripts/draw.py) turns `name.flow.yaml` into `name.svg` beside it. Both are committed, in a
`diagrams/` folder next to the page. Edit the YAML and redraw. Examples: [docs/ci/diagrams](../../../../../../docs/ci/diagrams/).

```yaml
title: Steps of 0 scope               # spoken name of the image
description: Check out, select, publish.   # the flow in words
width: 860                            # pixels, 880 at most
columns: [150, 430, 710]              # x of each column centre
gap: 34                               # optional space between rows; gaps: {3: 60} sets one row
nodes:
  select: {kind: step, col: 0, row: 0, width: 240, text: Run affected.py, note: "from the full history"}
  empty:  {kind: decision, col: 1, row: 0, text: "Anything\nselected?"}
edges:
  - {from: select, to: empty, label: done, style: main}
groups:
  - {label: Selection, note: "once per run", nodes: [select, empty], colour: orange}
```

`row` is a number from 0. A half (`1.5`) in `row` or `col` places a box between two of them. `\n` breaks a line.
Quote a text that ends in `?` or holds a colon.

| Field | Where | Meaning |
|---|---|---|
| `kind` | node | one kind of [palette.yaml](../palette.yaml) |
| `col`, `row` | node | column index and row number, halves allowed |
| `width` | node | minimum width in pixels; the box grows to fit its words |
| `text`, `note` | node | bold title, and a smaller line below it |
| `from`, `to`, `label` | edge | the two nodes, and the words on the arrow |
| `route` | edge | the path, see Routes |
| `offset` | edge | pixels that move a `lane` or `lane-left` further out |
| `style` | edge | `main`, `loop` or `exception`, to replace the automatic choice |
| `label`, `note`, `nodes`, `colour` | group | its words, its members, and `orange`, `violet`, `cyan`, `blue` or `slate` |

## Routes

| `route` | Path | Use |
|---|---|---|
| left out | straight down or across, else `fan` | main flow |
| `fan` | down, across just above the target row, down | one box to several, or wrapping to the next row |
| `join` | the same | several boxes into one |
| `tree` | right, up or down, right | decision tree |
| `side-down` | sideways, then down into the top | a side exit |
| `down-side` | down, then into the side | the second exit of a decision |
| `up-side` | up out of the top, then into the side | a return from a side box to an earlier box |
| `lane` | out to the right, down or up, back in | skipping a step, or a loop |
| `lane-left` | the same on the left | a second loop on the other side, or a loop beside a side box |

Two loops that share a side take different lanes: the inner one has no `offset`, and the outer one has an
`offset` that clears the inner group, such as 40.

`label` names an arrow: both exits of a decision, or the condition under which the next box runs.

## Colour and shape

[palette.yaml](../palette.yaml) is the one home of colours and shapes. Pick the kind by meaning.

| Kind | Shape | Colour |
|---|---|---|
| `start`, `end`, `trigger` | pill | blue |
| `input` | parallelogram | cyan |
| `step` | rounded box | green |
| `check` | cut corners | violet |
| `test` | bar | violet |
| `decision` | diamond | amber |
| `pass` | pill with a tick | blue |
| `fail` | box with a cross | rose |
| `exception` | box | rose |
| `skipped` | dashed box with a skip mark | grey |

Fills are opaque tints of the stroke colour, so lines never show through a box. Outcomes carry an icon and
every kind its own shape, so the meaning survives greyscale and colour blindness
([WCAG 1.4.1](https://www.w3.org/WAI/WCAG22/Understanding/use-of-color.html)). Charts carry no legend. A new kind
needs a meaning, a shape and these contrasts: 4.5:1 for text on its fill, and 3:1 for its stroke against the
canvas ([WCAG 1.4.11](https://www.w3.org/WAI/WCAG22/Understanding/non-text-contrast.html)).

## Arrows

| Style | Look | Chosen when |
|---|---|---|
| `main` | blue, solid | the flow goes on |
| `loop` | slate, solid | the arrow ends higher than it starts |
| `exception` | rose, dashed | either end is a `fail` or `exception` box |

A `tree` branch that rises is a main arrow. Every bend is a rounded corner. Edge labels read `yes` and `true` in
green, `no` and `false` in rose and every other word in slate.

## Groups

A group draws a dashed block behind the boxes it names. The block wraps the member boxes, the arrows between
them, the loop lanes among those arrows, the labels of arrows that start in the group, and any group nested
inside, plus 18 px of padding and a header for its label and note.

- Layout keeps boxes where `row` and `col` put them. Leave a larger `gaps` entry above the first row of a group
  (about 80 px with a note) and room at its sides for lanes.
- A nested group lists a subset of the members of the group around it. Without `colour`, the outermost group is
  orange, the next violet and a third cyan.
- A group fits on the canvas: start the first row low enough, and keep `columns` clear of the edges.
- A box that is not a member stays outside every block of other groups. `draw.py` reports a member list that
  breaks this, a label that covers a box or an arrow, a group that leaves the canvas and two groups that cross.

[example.flow.yaml](example.flow.yaml) draws [example.svg](example.svg): two nested groups, an input, three
decisions, two loops on the left lane with different offsets, and an exception box.

## Layout

- One main direction, aligned to the columns, with equal widths for boxes of one rank.
- A row of three or four reads left to right, then wraps to the next row with `fan`.
- Repeat an end box (`gate fails`) where that removes a long arrow.
- Words that qualify a box go in `note`, so the title stays short.

## What GitHub shows

The page loads the SVG as an image. Scripts stay off and outside files stay unloaded
([SVG as an image](https://developer.mozilla.org/en-US/docs/Web/SVG/Guides/SVG_as_an_Image)), so the generator uses
system fonts and plain `<text>`. HTML inside SVG (`foreignObject`) is missing in several viewers and design tools.
The background is transparent, so the image takes the colour of the page. Boxes carry their own opaque fill with dark text.
The light colours are made for a light page; on a dark page the boxes still read. Check every chart in the PNGs
of `draw.py --png`.

Centre the image on the page. GitHub keeps markdown images on the left, so embed it as HTML, with the alt text
in `alt`:

```html
<p align="center"><img src="diagrams/jobs.svg" alt="Job graph: scope, then lint, then the tests, then gate."></p>
```

## Slides and papers

Use the SVG, or the PNG of `draw.py --png`. For a paper, keep text at 8 pt or larger at the printed width.
