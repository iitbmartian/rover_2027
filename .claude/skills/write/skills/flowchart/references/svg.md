# Coloured SVG diagrams

[scripts/draw.py](../scripts/draw.py) turns `name.flow.yaml` into `name.svg` beside it. Both are committed, in a
`diagrams/` folder next to the page. Edit the YAML and redraw. Examples: [docs/ci/diagrams](../../../../../../docs/ci/diagrams/).

```yaml
title: Steps of 0 scope               # spoken name of the image
description: Check out, select, publish.   # the flow in words
width: 860                            # pixels, 880 at most
columns: [150, 430, 710]              # x of each column centre
arrow: waits for the step before      # optional legend text for arrows
gap: 34                               # optional space between rows; gaps: {3: 60} sets one row
nodes:
  select: {kind: step, col: 0, row: 0, width: 240, text: Run affected.py, note: "from the full history"}
  empty:  {kind: decision, col: 1, row: 0, text: "Anything\nselected?"}
edges:
  - {from: select, to: empty}
```

`row` is a number from 0. A half (`1.5`) in `row` or `col` places a box between two of them. `\n` breaks a line.

## Routes

| `route` | Path | Use |
|---|---|---|
| left out | straight down or across, else `fan` | main flow |
| `fan` | down, across just above the target row, down | one box to several, or wrapping to the next row |
| `join` | the same | several boxes into one |
| `tree` | right, up or down, right | decision tree |
| `side-down` | sideways, then down into the top | a side exit |
| `down-side` | down, then into the side | the second exit of a decision |
| `lane` | out to the right, down or up, back in | skipping a step, or a loop |

`label` names an arrow: both exits of a decision, or the condition under which the next box runs.

## Colour and shape

[palette.yaml](../palette.yaml) is the one home of colours. Pick the kind by meaning: `trigger`, `step`, `check`,
`test`, `decision`, `pass`, `fail`, `skipped`. Each has its own shape, and outcomes carry an icon, so the meaning
survives greyscale and colour blindness ([WCAG 1.4.1](https://www.w3.org/WAI/WCAG22/Understanding/use-of-color.html)).
The legend appears by itself. A new kind needs a meaning, a shape and these contrasts: 4.5:1 for text on its fill,
and 3:1 for its stroke against the canvas
([WCAG 1.4.11](https://www.w3.org/WAI/WCAG22/Understanding/non-text-contrast.html)). Hues follow the
[Okabe-Ito](https://jfly.uni-koeln.de/color/) set.

## Layout

- One main direction, aligned to the columns, with equal widths for boxes of one rank.
- A row of three or four reads left to right, then wraps to the next row with `fan`.
- Repeat an end box (`gate fails`) where that removes a long arrow.
- Words that qualify a box go in `note`, so the title stays short.

## What GitHub shows

The page loads the SVG as an image. Scripts stay off and outside files stay unloaded
([SVG as an image](https://developer.mozilla.org/en-US/docs/Web/SVG/Guides/SVG_as_an_Image)), so the generator uses
system fonts and plain `<text>`. HTML inside SVG (`foreignObject`) is missing in several viewers and design tools.
The image has no background, so it sits on a light or dark page. Boxes carry their own light fill with dark text;
arrows, edge labels and the legend use the `free` grey of the palette. Check every chart on both.

## Slides and papers

Use the SVG, or the PNG of `draw.py --png`. For a paper, keep text at 8 pt or larger at the printed width.
