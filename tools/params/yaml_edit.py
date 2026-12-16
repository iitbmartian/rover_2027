"""Changes one value in a parameter file and leaves every other character as it is. No ROS."""

import re

import yaml


class EditError(Exception):
    """The value cannot be changed in this file; the text is for a person."""


class YamlEdit:
    """Finds the place of a node's parameter in the text of a file and replaces it there.

    Example:
        YamlEdit.replace("a:\\n  ros__parameters:\\n    kp: 1.0  # gain\\n", "a", "kp", 2.5)
        # "a:\\n  ros__parameters:\\n    kp: 2.5  # gain\\n"
    """

    @classmethod
    def replace(cls, text, node, name, value):
        """The text with the new value. EditError when the file does not hold it in one place."""
        place = cls._place(text, node, name)
        if place is None:
            raise EditError(f"{name} of {node} is not in the file")
        if isinstance(place, yaml.SequenceNode) and not place.flow_style:
            raise EditError(f"{name} is a list over several lines: change it by hand")
        start, end = place.start_mark.index, place.end_mark.index
        changed = text[:start] + cls._words(value) + text[end:]
        if cls._read(changed, node, name) != value:
            raise EditError(f"{name} could not be changed safely")
        return changed

    @staticmethod
    def _words(value):
        if isinstance(value, float):
            words = repr(value)
            mantissa, e, exponent = words.partition("e")
            # YAML reads 1e-05 as text, and 1.0e-05 as a number
            return words if not e or "." in mantissa else f"{mantissa}.0e{exponent}"
        return yaml.safe_dump(value, default_flow_style=True, width=10**6).split("\n...")[0].strip()

    @classmethod
    def _place(cls, text, node, name):
        """The yaml node of the value: the node's own block wins over a wildcard one."""
        root = yaml.compose(text)
        found = {}
        for key, body in root.value if isinstance(root, yaml.MappingNode) else ():
            rank = cls._rank(key.value, node)
            for inner, parameters in (
                body.value if rank and isinstance(body, yaml.MappingNode) else ()
            ):
                if inner.value == "ros__parameters":
                    found.setdefault(rank, {}).update(cls._flat(parameters))
        return found.get(2, {}).get(name) or found.get(1, {}).get(name)

    @staticmethod
    def _rank(key, node):
        if key.lstrip("/") == node:
            return 2
        pattern = re.escape(key if key.startswith("/") else "/" + key)
        pattern = pattern.replace(r"\*\*", ".*").replace(r"\*", "[^/]*")
        return 1 if "*" in key and re.fullmatch(pattern, "/" + node) else 0

    @classmethod
    def _flat(cls, mapping, prefix=""):
        out = {}
        for key, value in mapping.value if isinstance(mapping, yaml.MappingNode) else ():
            if isinstance(value, yaml.MappingNode) and value.value:
                out.update(cls._flat(value, f"{prefix}{key.value}."))
            else:
                out[prefix + key.value] = value
        return out

    @classmethod
    def _read(cls, text, node, name):
        try:
            place = cls._place(text, node, name)
        except yaml.YAMLError:
            return None
        return None if place is None else yaml.SafeLoader("").construct_object(place, deep=True)
