class EscapeFilter:
    """Drops escape sequences, such as the arrow keys' ESC [ A, so their letters are not keys.

    Example:
        >>> keys = EscapeFilter()
        >>> [keys.feed(c) for c in "\\x1b[Aw"]
        [None, None, None, 'w']
    """

    def __init__(self):
        self.state = 0  # 0 plain, 1 after ESC, 2 inside a sequence

    def feed(self, ch):
        """The key to press for this character, or None."""
        if self.state == 0:
            if ch == "\x1b":
                self.state = 1
                return None
            return ch
        if self.state == 1:
            if ch in "[O":
                self.state = 2
                return None
            self.state = 0
            return self.feed(ch)  # a lone ESC, the next key is a key
        if "@" <= ch <= "~":  # the final byte ends the sequence
            self.state = 0
        return None
