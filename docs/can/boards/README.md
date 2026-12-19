# CAN board node architecture report

Sources of `../rover_can_boards_architecture.pdf`: how the board nodes of
[rover_can_boards](../../../src/hardware/can_bus/rover_can_boards/README.md) decode and encode the frames of their
boards, judge the heartbeat, handle restarts, and report what they do. The page layout, fonts, colours
and diagram style are those of the CAN bus report in [architecture](../architecture/README.md).

## Build

XeLaTeX and latexmk come with MiKTeX or TeX Live; pdftocairo comes with Poppler.

1. Diagrams: from inside `diagrams/`, run `xelatex NAME.tex` for each `.tex` except the style files
   (`hwstyle.tex`, `mrtcolors.tex`, `canstyle.tex`). Each diagram is compiled to its own PDF, which the report includes.
2. Report: from this folder, run `latexmk -outdir=<temporary folder> main.tex` (XeLaTeX is set in `latexmkrc`). Copy
   `main.pdf` from there to `../rover_can_boards_architecture.pdf`.
3. Overview picture: `pdftocairo -r 200 -singlefile -png diagrams/context.pdf ../rover_can_boards_architecture`
   (pdftocairo keeps the thin arrow lines).
4. Check: render the pages with `pdftocairo -r 80 -png main.pdf p` in the temporary folder and look at each one, and
   search `main.log` for `Overfull`.

Build files (`.aux`, `.log`, `.xdv`, `.fls`, `.fdb_latexmk`, `main.pdf`) stay out of the repository.

## Layout

| Path | Content |
|---|---|
| `main.tex` | Text of the report |
| `preamble.tex` | Page layout, heading styles, colours, table and caption style; `\tp` prints its text as typed, so `_` is written plainly |
| `diagrams/*.tex` | One standalone TikZ source per figure, with its compiled `.pdf` |
| `diagrams/ros_graph.svg` | The ROS graph of the real rover: every node and topic from the gamepad to the CAN wire, with the brake above each command mux. Not in the report; a change of a topic or node is made here by hand |
| `diagrams/hwstyle.tex`, `mrtcolors.tex` | Shared diagram style and palette, the same as the CAN bus report |
| `diagrams/canstyle.tex` | Arrow, label and topic styles for these diagrams |

## Sections and figures

| Section | Figure | Source |
|---|---|---|
| 1 Overview, ownership | 1.1 Where the board nodes sit | `context` |
| 2 From boards.yaml to the parameters | | |
| 3 Inside a board node | 3.1 The parts of a board node | `node_flow` |
| 4 Callbacks, executor and timers, topics and QoS | 4.1 The callbacks in one executor thread | `executor` |
| 5 Frame rules | | |
| 6 Decoding and encoding one frame | 6.1 Decoding and encoding, byte by byte | `codec` |
| 7 The heartbeat | 7.1 Heartbeat exchange, 7.2 Verdicts and reasons | `heartbeat`, `readiness` |
| 8 Command mux, safe frames and accepting commands | | |
| 9 Live and restart parameters | 9.1 Live value or restart | `restart` |
| 10 Seeing what it does | | |
| 11 When something fails | | |
