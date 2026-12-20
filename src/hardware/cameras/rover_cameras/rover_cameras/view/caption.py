"""The line of text over the picture of the viewer. No rclpy, no cv2."""


class Caption:
    """Says what is shown, which camera the arrow keys turn, and when the picture is not live.

    A frozen picture looks live, so a picture older than `stale_after` seconds, or none yet, is
    announced.

    Example:
        >>> Caption(stale_after=1.0).text(["cam1", "cam2"], mode=2, target=0, age=0.1)
        'cam2 large   arrows turn cam1   keys 1-2 pick, q quits'
    """

    def __init__(self, stale_after):
        self.stale_after = stale_after

    def text(self, names, mode, target, age):
        """names: camera names, or empty before the tiler told them. mode: 0 grid, N the Nth large.
        target: index of the camera the arrows turn. age: seconds since the last picture, None
        for none yet."""
        warning = "NO PICTURE   " if age is None or age > self.stale_after else ""
        if not names:
            return f"{warning}waiting for the camera names"
        if mode == 0:
            shown = "grid"
        elif mode <= len(names):
            shown = f"{names[mode - 1]} large"
        else:
            shown = f"mode {mode}"
        turned = names[target] if target < len(names) else "?"
        picks = f"1-{min(9, len(names))}"
        return f"{warning}{shown}   arrows turn {turned}   keys {picks} pick, q quits"
