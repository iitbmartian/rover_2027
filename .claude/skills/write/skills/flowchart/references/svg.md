# Standalone files for slides, papers and posters

Use this when the person asks for a file, or the target shows Mermaid as source text.

## Export from Mermaid

Keep the `.mmd` source next to the export, so the figure can be regenerated.

```bash
mmdc -i estop.mmd -o estop.svg -b white    # web and most slide tools
mmdc -i estop.mmd -o estop.pdf --pdfFit    # LaTeX
mmdc -i estop.mmd -o estop.png -s 3 -b white
```

Mermaid SVG draws labels as HTML inside the SVG, which some design and office tools drop. Open the file in the
target tool. Use the PNG or PDF export when text is missing there.

## Hand-written SVG

Choose this when the layout must be exact, for example a paper figure at a fixed column width.

1. List nodes (with type) and edges (with labels) before placing anything.
2. Place on a grid, one row per step, main path straight, loops in a side lane.
3. Use `<rect>`, `<path>` and `<text>` with a generic font stack, one arrowhead `<marker>`, a white background
   `<rect>` and a tight `viewBox`.
4. Size each box from its longest line, about 0.6 of the font size per character, plus padding.
5. Keep text at 8 pt or larger at the printed size, and check the figure in greyscale.
6. Open it in a browser, take a screenshot and look for overflow, overlap and lines through boxes.
