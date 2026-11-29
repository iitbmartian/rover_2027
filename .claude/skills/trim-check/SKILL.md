---
name: trim-check
description: Check that everything just written or added is needed, nothing is redundant, and nothing reads like generated filler. Use before every commit and whenever you add or change a README, docs, comments, docstrings, config, scripts, tests or whole files, or when asked to review, tidy, trim or de-slop the repo or a diff. Also use right after writing a new package, even if nobody asked for a cleanup.
---

# trim-check

Run this on your own work before committing. The aim is a repo that looks like a careful team wrote it:
every file, line and sentence is there for a reason, said once, in plain words.

## Steps

1. Scan what you added, from the repo root:
   `python3 .claude/skills/trim-check/scripts/slop_scan.py`
   It checks the lines added since `HEAD` plus new files. `--all` scans every tracked file, and you can pass paths.
   It reports leads such as filler words, dashes used as punctuation, long comment blocks, comments that
   tell history, leftover TODOs, and long lines repeated in two files. Not every lead is a problem.
2. List what you added: files, sections, functions, comments, config keys. Put each through the questions below.
3. Delete or shorten what fails. Do not explain the cleanup in the commit, just make it.
4. Run the scan again and the repo checks (`pre-commit run --all-files`). Commit.

## Questions for every addition

- **Is it needed?** Would anything break, or would a reader be lost, without it? A file nobody reads, a config
  key nothing uses, a folder holding only a README, a placeholder with no plan: delete it.
- **Is it said already?** Search for the same fact in the README, the docs, a comment, a docstring, another
  package. Keep one copy in the place a reader looks first and remove the others.
- **Is it in the right place?** Build steps in the root README, package details in the package README, why a
  line is odd in a one-line comment next to it, history in the commit message.
- **Is it true and checked?** A claim about the code is read from the code, a number comes from a run.
  If you could not check it, say it is unchecked or leave it out.

## What to cut

- Comments that repeat the code (`# loop over wheels`). Keep a comment only when it says why.
- Comment blocks longer than a few lines. Write one sentence, or move the explanation to the docs.
- Docstrings that restate the function name. One line for what, one more only for what is not obvious.
- READMEs that open with "This package provides" or end with a summary of themselves. Start with what it is and
  how to run it. No overview, introduction or table-of-contents headings in short files.
- Bold labels on every bullet, and bullet lists where a sentence would do.
- Words that add nothing: robust, seamless, comprehensive, leverage, utilise, powerful, best practices, "note that",
  "in order to", "ensure that". Say the plain thing.
- Dashes as punctuation. Use a comma or a full stop. Semicolons are rarely needed.
- History in files: "previously", "used to", "now uses", "no longer". That belongs in the commit message.
- Emoji anywhere except commit subjects. Gitmoji at the start of a commit subject is the one place they go.
- Hedging and padding: "it is worth noting", "as mentioned above", lists of three because three sounds good.
- Defensive code for cases that cannot happen, and abstractions with one user. Add an interface when there
  are two implementations or a test needs a fake.
- Dead code, unused imports, unused files, commented-out code, generated output that can be regenerated.

## What to keep

- Every working feature, mode, node and tool. Trimming removes repetition and dead code, never a major
  functionality. Removing one is a decision for the person, asked by name.

- A comment that explains a surprising choice, a unit or a sign convention.
- A test for each behavior and each bug that was fixed.
- Warnings about real hazards, written once where the reader will hit them.
- Short and specific beats long and general. If a sentence could sit in any project's README, delete it.

## Finish

Report in a few lines what you removed or shortened and anything you left on purpose (a flagged lead that is
fine, such as a license field that is still `TODO`). Do not write a report file.
