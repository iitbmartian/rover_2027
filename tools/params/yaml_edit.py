"""Changes one value in a parameter file and leaves every other character as it is. No ROS."""

import functools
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

    @staticmethod
    @functools.lru_cache(maxsize=64)
    def _compose(text):
        """The yaml nodes of a text: a file is asked for each of its values."""
        return yaml.compose(text)

    @classmethod
    def describe(cls, text, node, name):
        """(block of the file, the comment beside the value), None when it has no such value."""
        found = cls._find(text, node, name)
        return None if found is None else (found[0], cls._comment(text, found[1]))

    @staticmethod
    def _comment(text, place):
        line = text[place.end_mark.index :].split("\n", 1)[0]
        return line.split("#", 1)[1].strip() if "#" in line else ""

    @classmethod
    def leaves(cls, text):
        """[(path, value, comment)] of every value of any YAML file; path is a tuple of keys. A
        file that is a list has the number of the entry, from 1, as the first key."""
        root = cls._compose(text)
        return [
            (
                path,
                yaml.SafeLoader("").construct_object(place, deep=True),
                cls._comment(text, place),
            )
            for path, place in cls._leaves(root, ())
        ]

    @classmethod
    def _leaves(cls, node, path):
        if not path and isinstance(node, yaml.SequenceNode):
            for number, entry in enumerate(node.value, start=1):
                yield from cls._leaves(entry, (str(number),))
        for key, value in node.value if isinstance(node, yaml.MappingNode) else ():
            if isinstance(value, yaml.MappingNode) and value.value:
                yield from cls._leaves(value, (*path, key.value))
            else:
                yield (*path, key.value), value

    @classmethod
    def replace_path(cls, text, path, value):
        """As replace, for the value at a path of keys in any YAML file."""
        place = dict(cls._leaves(cls._compose(text), ())).get(tuple(path))
        name = ".".join(path)
        if place is None:
            raise EditError(f"{name} is not in the file")
        return cls._put(text, place, name, value, lambda new: cls._at(new, path))

    @classmethod
    def _at(cls, text, path):
        return next((v for p, v, _ in cls.leaves(text) if p == tuple(path)), None)

    @classmethod
    def replace(cls, text, node, name, value):
        """The text with the new value. EditError when the file does not hold it in one place."""
        place = cls._place(text, node, name)
        if place is None:
            raise EditError(f"{name} of {node} is not in the file")
        return cls._put(text, place, name, value, lambda new: cls._read(new, node, name))

    @classmethod
    def _put(cls, text, place, name, value, read):
        """The text with the value in this place; read(text) must then give the value back."""
        if isinstance(place, yaml.SequenceNode) and not place.flow_style:
            raise EditError(f"{name} is a list over several lines: change it by hand")
        changed = text[: place.start_mark.index] + cls._words(value) + text[place.end_mark.index :]
        try:
            kept = read(changed) == value
        except yaml.YAMLError:
            kept = False
        if not kept:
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
        found = cls._find(text, node, name)
        return None if found is None else found[1]

    @classmethod
    def _find(cls, text, node, name):
        """(block, yaml node) of the value: the node's own block wins over a wildcard one."""
        root = cls._compose(text)
        found = {}
        for key, body in root.value if isinstance(root, yaml.MappingNode) else ():
            rank = cls._rank(key.value, node)
            if not rank or not isinstance(body, yaml.MappingNode):
                continue
            for inner, parameters in body.value:
                place = (
                    cls._flat(parameters).get(name) if inner.value == "ros__parameters" else None
                )
                if place is not None:
                    found[rank] = (key.value, place)
        return found.get(2) or found.get(1)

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
