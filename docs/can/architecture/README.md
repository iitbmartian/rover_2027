# CAN bus architecture report

Sources of `../rover_can_architecture.pdf`: how `rover_can_bus` lets a Linux computer with SocketCAN talk to CAN boards, with every
thread, worker and data path. The board nodes have their own report in [boards](../boards/README.md). The page layout, fonts, colours and diagram style follow the IRC 2027 report.

## Build

1. Diagrams: from inside `diagrams/`, run `xelatex NAME.tex` for each `.tex` except the style files
   (`hwstyle.tex`, `mrtcolors.tex`, `canstyle.tex`). Each diagram is compiled to its own PDF, which the report includes.
2. Report: from this folder, run `latexmk main.tex` (XeLaTeX is set in `latexmkrc`). Copy `main.pdf` to
   `../rover_can_architecture.pdf`.
3. Overview picture: `pdftocairo -r 200 -singlefile -png diagrams/system_overview.pdf ../rover_can_architecture` (pdftocairo keeps the thin arrow lines).

Build files (`.aux`, `.log`, `.xdv`, `.fls`, `.fdb_latexmk`, `main.pdf`) are not kept in the repository; build in a temporary folder with `-output-directory`.

## Layout

| Path | Content |
|---|---|
| `main.tex` | Text of the report |
| `preamble.tex` | Page layout, heading styles, colours, table and caption style |
| `diagrams/*.tex` | One standalone TikZ source per figure, with its compiled `.pdf` |
| `diagrams/hwstyle.tex`, `mrtcolors.tex` | Shared diagram style and palette, copied from the IRC report |
| `diagrams/canstyle.tex` | Arrow, label and topic styles for these diagrams |

## Figures

| Figure | Source |
|---|---|
| 1.1 System overview | `system_overview` |
| 2.1 Driver threads and data flow | `driver_threads` |
| 3.1 Heartbeat exchange | `heartbeat` |
| 4.1 Health states | `health_states` |
| 5.1 Supervisor | `supervisor_flow` |
| 6.1 Command path | `command_path` |
| 7.1 Changing values | `live_values` |
