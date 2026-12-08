"""The Markdown text of a simulator report."""

from collections import Counter
from dataclasses import dataclass

from .results import TreeState


@dataclass(frozen=True)
class SimReport:
    command: str
    code: int
    cases: tuple
    tree: TreeState
    not_run: tuple  # (what, why)

    def text(self, date) -> str:
        verdict = "FAILED" if self.code else "passed" if self.cases else "no test ran"
        lines = [f"## Simulator tests: {verdict}", ""]
        lines += [f"- Commit: {self.tree.commit} ({self.tree.branch})", f"- Tree: {self._tree()}"]
        lines += [f"- Date: {date}", f"- Ran: `{self.command}`", "", "### Results", ""]
        lines += self._results()
        lines += self._named("Failed", [c for c in self.cases if c.outcome == "failed"])
        lines += self._named("Retried once", [c for c in self.cases if c.retried])
        lines += ["", "### Not run", ""]
        skipped = [c for c in self.cases if c.outcome == "skipped"]
        lines += [f"- {c.package} {c.name}: {c.reason or 'skipped'}" for c in skipped]
        lines += [f"- {what}: {why}" for what, why in self.not_run]
        if self.tree.changes:
            lines += ["", "### Uncommitted files", "", "```text", *self.tree.changes, "```"]
        return "\n".join(lines) + "\n"

    def _tree(self):
        count = len(self.tree.changes)
        return f"{count} uncommitted entries, listed below" if count else "clean"

    def _results(self):
        if not self.cases:
            return ["There is no test result."]
        counts = Counter((c.package, c.outcome) for c in self.cases)
        rows = ["| package | passed | failed | skipped |", "|---|---|---|---|"]
        for name in sorted({c.package for c in self.cases}):
            numbers = (counts[name, o] for o in ("passed", "failed", "skipped"))
            rows.append("| {} | {} | {} | {} |".format(name, *numbers))
        return rows

    @staticmethod
    def _named(title, cases):
        if not cases:
            return []
        return ["", f"{title}:", "", *[f"- {c.package} {c.name}" for c in cases]]
