"""The wait after joint_states were lost: the loops stay off until the command has been at rest."""


class RestRule:
    """Tells whether the loops must still wait after a loss of joint_states. No ROS.

    A rover that stopped because joint_states went silent does not drive off by itself when they
    return: the setpoints must be at rest once first. Before the first joint_states nothing was
    stopped, so nothing waits.

    Example:
        rule = RestRule()
        rule.follow(feedback=True, at_rest=False)   # False, nothing was lost
        rule.follow(feedback=False, at_rest=False)  # True, lost
        rule.follow(feedback=True, at_rest=False)   # True, still asked to move
        rule.follow(feedback=True, at_rest=True)    # False, rested once
    """

    def __init__(self):
        self._had_feedback = False
        self.waiting = False

    def follow(self, feedback, at_rest):
        """Take what the step saw; returns True while the loops must wait."""
        if feedback:
            self._had_feedback = True
            if self.waiting and at_rest:
                self.waiting = False
        elif self._had_feedback:
            self.waiting = True
        return self.waiting
