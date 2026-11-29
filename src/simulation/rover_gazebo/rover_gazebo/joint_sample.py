"""Pick the wanted joints out of a JointState, and say whether the readings can be used."""

import math


def read_joints(msg, wanted):
    """Return ({name: (position, velocity)}, usable). usable is False if any value is not finite.

    A reading the message does not carry counts as zero.
    """
    sample = {}
    for i, name in enumerate(msg.name):
        if name in wanted:
            position = msg.position[i] if i < len(msg.position) else 0.0
            velocity = msg.velocity[i] if i < len(msg.velocity) else 0.0
            sample[name] = (position, velocity)
    return sample, all(math.isfinite(v) for pair in sample.values() for v in pair)
