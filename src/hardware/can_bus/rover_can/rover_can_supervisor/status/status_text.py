"""The status rows as plain text: the answer to `status`, and the report of a snapshot."""


class StatusText:
    """Formats Rows as lines, one per row, with the values below. Holds no state.

    Example:
        >>> from rover_can_supervisor.status.readings import Row
        >>> StatusText.lines([Row("can_supervisor: overall", "ok", "all ok", {})], "can_supervisor")
        ['ok     overall: all ok']
    """

    @staticmethod
    def lines(rows, prefix, boards=None, bus=""):
        """One line per row; `boards` (names) and `bus` limit the rows, the overall row stays.

        A row of a board is kept when its name is in `boards`, or, with only a bus given, when its
        `bus` value is that bus.
        """
        found = []
        for row in rows:
            name = row.name.removeprefix(f"{prefix}: ")
            if StatusText._kept(name, row, boards, bus):
                found.append(f"{row.level:<6} {name}: {row.message}")
        return found

    @staticmethod
    def report(rows, prefix):
        """Every row with its values, for the report of a snapshot."""
        out = []
        for row in rows:
            out.append(f"[{row.level}] {row.name.removeprefix(f'{prefix}: ')}: {row.message}")
            out += [f"    {key} = {value}" for key, value in row.values.items()]
        return "\n".join(out)

    @staticmethod
    def _kept(name, row, boards, bus):
        if name == "overall" or not (boards or bus):
            return True
        if name.startswith("board "):
            if boards:
                return name.removeprefix("board ") in boards
            return row.values.get("bus") == bus
        if name.startswith("bus "):
            return not boards and (not bus or name.removeprefix("bus ") == bus)
        return not boards and not bus
