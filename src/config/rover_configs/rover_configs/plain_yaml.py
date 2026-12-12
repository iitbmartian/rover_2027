"""YAML for ROS parameter files: never an anchor or an alias."""

import yaml


class PlainYaml(yaml.SafeDumper):
    """A YAML dumper that repeats a value used twice, instead of an anchor and an alias.

    Without it a shared list is written as `&id001` and `*id001`, and the ROS parameter parser
    stops the node with "Will not support aliasing".

    Example:
        >>> shared = [1, 2]
        >>> print(yaml.dump({"a": shared, "b": shared}, Dumper=PlainYaml))  # doctest: +SKIP
        a:
        - 1
        - 2
        b:
        - 1
        - 2
    """

    def ignore_aliases(self, data):
        return True
