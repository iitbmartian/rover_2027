"""Merge the parameter files of one node into one table of values, the way ROS loads them."""

import re
from pathlib import Path

import yaml

LAUNCH = "launch argument"


class ParamMerger:
    """Merges an ordered list of parameter files for one node; a later entry wins.

    Rules, as rcl loads `--params-file` arguments: a block applies when its key is the node's name
    (with or without the leading slash) or a wildcard that matches the node's full name (`/**`,
    `/*`, `/ns/**`). Inside one file the wildcard blocks are applied first and the node's own block
    after them; across files the later file wins whatever kind of block it holds. An entry may
    also be a plain dict, which is a launch value such as {"use_sim_time": True}.

    Example:
        >>> files = ["limits.yaml", "estop.yaml", {"use_sim_time": False}]
        >>> merged = ParamMerger().merge("estop", files)
        >>> merged["start_stopped"]
        {'value': False, 'origin': 'estop.yaml'}
    """

    def __init__(self, labeler=str):
        self._label = labeler  # path -> the text that names the file in the dump

    def merge(self, node, entries, namespace="/"):
        """{dotted parameter name: {"value": v, "origin": file}} of `node`; FileNotFoundError for a
        missing file."""
        full = "/" + "/".join(p for p in (*namespace.split("/"), node.lstrip("/")) if p)
        merged = {}
        for entry in entries:
            if isinstance(entry, dict):
                for name, value in self._flatten(entry):
                    merged[name] = {"value": value, "origin": LAUNCH}
                continue
            origin = self._label(entry)
            for block in self._blocks(entry, full):
                for name, value in self._flatten(block):
                    merged[name] = {"value": value, "origin": origin}
        return merged

    def _blocks(self, path, full):
        """The ros__parameters of the file that apply to the node: wildcards first, then its own."""
        text = Path(path).read_text(encoding="utf-8")
        blocks = yaml.safe_load(text) or {}
        wild, own = [], []
        for key, body in blocks.items():
            params = (body or {}).get("ros__parameters") or {}
            key = str(key)
            if key.lstrip("/") == full.lstrip("/"):
                own.append(params)
            elif "*" in key and self._matches(key, full):
                wild.append(params)
        return [*wild, *own]

    @staticmethod
    def _matches(pattern, full):
        pattern = pattern if pattern.startswith("/") else "/" + pattern
        regex = re.escape(pattern).replace(r"\*\*", ".*").replace(r"\*", "[^/]*")
        return re.fullmatch(regex, full) is not None

    @staticmethod
    def _flatten(tree, prefix=""):
        for key, value in tree.items():
            name = f"{prefix}.{key}" if prefix else str(key)
            if isinstance(value, dict) and value:
                yield from ParamMerger._flatten(value, name)
            else:
                yield name, value
