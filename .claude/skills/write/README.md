# write skills

Wording of prose and names, and the documentation inside code.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [write:content](#writecontent) | [SKILL.md](skills/content/SKILL.md) |
| [write:code-docs](#writecode-docs) | [SKILL.md](skills/code-docs/SKILL.md) |

## write:content

Sets the style for prose and names, with depth chosen by content type.

**When:** Naming or renaming anything, or writing a README, doc, comment, log message, skill, commit or PR text.

**Steps**

1. Name the reader and the content type, and take the length from the depth table.
2. State what is true or what to do, in the present, one idea per sentence.
3. Take names, numbers and units from the code or a run.
4. Check the draft once, then run the wording check.

**The person:** Is asked when a required fact is still unknown.

**Outputs:** Text a person joining next year can follow.

| File | Open it |
|---|---|
| [naming.md](skills/content/references/naming.md) | before naming or renaming a file, folder, package, node, class, function or branch |
| [hard-cases.md](skills/content/references/hard-cases.md) | before a warning, safety limit, test status, known gap, prohibition or refusal |
| [rewrites.md](skills/content/references/rewrites.md) | when editing existing prose |
| [prose_check.py](skills/content/scripts/prose_check.py) | after any text change: added lines, named files, or a draft on standard input |

## write:code-docs

Sets what each code element says, in the language's own comment format, and how examples stay true.

**When:** Adding or changing a code, launch, YAML or interface file, or "document this".

**Steps**

1. Load `write:content`.
2. Read the reference for the file in hand, then the code itself.
3. Give main files a header and each public class an example.
4. Prove each example and run the checks.

**The person:** Reads the result in the diff.

**Outputs:** File headers, docstrings, class examples and config comments that match the code.

| File | Open it |
|---|---|
| [python.md](skills/code-docs/references/python.md) | for Python files and scripts |
| [launch.md](skills/code-docs/references/launch.md) | for `*.launch.py` |
| [cpp.md](skills/code-docs/references/cpp.md) | for C++ under `src/` |
| [csharp.md](skills/code-docs/references/csharp.md) | for C# |
| [embedded.md](skills/code-docs/references/embedded.md) | for anything under `firmware/` |
| [config.md](skills/code-docs/references/config.md) | for YAML, msg, srv and action files |
| [readme.md](skills/code-docs/references/readme.md) | for a package README: usage, what all, debugging, where things are, tests |

## write:report

Clear reports after a failure, a debugging session, a rover incident, a bug or a decision: summary first, evidence
from runs, causes kept apart from guesses, saved under `docs/reports/`. Open [SKILL.md](skills/report/SKILL.md),
then the template for the report type in [skills/report/references/](skills/report/references/).

## write:flowchart

Coloured SVG diagrams for READMEs and docs, drawn from editable YAML by
[draw.py](skills/flowchart/scripts/draw.py) with the colours of [palette.yaml](skills/flowchart/palette.yaml).
Each has a transparent background, colour by role, arrows by flow, loop or exception, and dashed groups around
loops and phases, and sits centred on the page. Mermaid covers PR text and sequences. Open
[SKILL.md](skills/flowchart/SKILL.md); references are in [skills/flowchart/references/](skills/flowchart/references/).
