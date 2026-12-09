"""The steering modes as mobility published them. The teleop defines none of its own."""


class LearnedModes:
    """The modes in operator order and the role of each axis in each, learned from
    mobility/steer_modes. Empty until the list has arrived.

    Example:
        >>> modes = LearnedModes({"speed", "yaw"})
        >>> modes.learn((("ackermann", "speed", "none", "yaw"),))
        []
        >>> modes.by_number(1)
        'ackermann'
    """

    NONE = ("none", "none", "none")

    def __init__(self, known_roles):
        self._known = set(known_roles)
        self._roles = {}

    def learn(self, rows):
        """Replace the list with rows of (name, linear x, linear y, angular z).

        A role without a gain here counts as none. Returns the roles that were not known.
        """
        self._roles = {name: tuple(self._kept(roles)) for name, *roles in rows}
        return [role for _, *roles in rows for role in roles if self._unknown(role)]

    @property
    def names(self):
        """The mode names in their order."""
        return tuple(self._roles)

    def roles(self, name):
        """The roles of (linear x, linear y, angular z), all none for a mode not known."""
        return self._roles.get(name, self.NONE)

    def by_number(self, number):
        """The mode of a number key, counted from 1, or None."""
        names = self.names
        return names[number - 1] if 1 <= number <= len(names) else None

    def by_key(self, key):
        """The mode of a number key such as "2" or "KP_2", or None for any other key."""
        digits = key.removeprefix("KP_")
        return self.by_number(int(digits)) if digits.isascii() and digits.isdecimal() else None

    def after(self, current):
        """The mode that follows `current`, wrapping round; the first when current is not known.
        None while no list has arrived.
        """
        names = self.names
        if not names:
            return None
        if current not in names:
            return names[0]
        return names[(names.index(current) + 1) % len(names)]

    def _unknown(self, role):
        return role != "none" and role not in self._known

    def _kept(self, roles):
        return ["none" if self._unknown(role) else role for role in roles]
