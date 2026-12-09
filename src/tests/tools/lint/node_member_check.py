#!/usr/bin/env python3
"""A node must not reuse the name of a member of rclpy's Node for something of its own.

Node keeps its context, executor, handle, timers and the lists of its clients and services in
attributes and properties of its own. A subclass that sets `self.context = "arm"` or
`self._clients = {}` replaces one of them, and the node then fails far from the line that did it:
`create_timer` reads `self.context` and stops with "'str' object has no attribute 'handle'". The
rule finds every class that derives from Node, in the repository or through another class of the
repository, and reports a name that it assigns on self, sets in its class body or defines as a
property, when the name is one of Node's. A method of Node may still be overridden (destroy_node).
"""

import ast
import sys
from pathlib import Path

from contract_check import NOT_OURS as _NOT_OURS

REPO = Path(__file__).resolve().parents[4]
NODE_BASES = {"Node", "LifecycleNode"}
NOT_OURS = _NOT_OURS - {"tests"}  # the fakes and probes of the tests are nodes too

# data members of rclpy.node.Node (Jazzy): a property or an attribute the node's own code reads.
# clock, logger and namespace are no members in Jazzy (get_clock() and the like are), but a
# same-name attribute would hide the next release's property. name is left out: a fake keeps its
# board's name in self.name today and Node has get_name() only.
NODE_DATA = {
    "context",
    "clock",
    "logger",
    "namespace",
    "executor",
    "handle",
    "default_callback_group",
    "destruction_requested",
    "publishers",
    "subscriptions",
    "clients",
    "services",
    "timers",
    "guards",
    "waitables",
    "_context",
    "_parameters",
    "_parameter_overrides",
    "_descriptors",
    "_allow_undeclared_parameters",
    "_publishers",
    "_subscriptions",
    "_clients",
    "_services",
    "_timers",
    "_guards",
    "_default_callback_group",
    "_rate_group",
    "_pre_set_parameters_callbacks",
    "_on_set_parameters_callbacks",
    "_post_set_parameters_callbacks",
    "_logger",
    "_clock",
    "_time_source",
    "_executor",
    "_parameter_service",
    "_parameter_event_publisher",
}
# methods of Node: assigning one on self hides it, and defining one in the class is an override
NODE_METHODS = {
    "get_name",
    "get_namespace",
    "get_clock",
    "get_logger",
    "get_fully_qualified_name",
    "create_publisher",
    "create_subscription",
    "create_client",
    "create_service",
    "create_timer",
    "create_guard_condition",
    "create_rate",
    "destroy_publisher",
    "destroy_subscription",
    "destroy_client",
    "destroy_service",
    "destroy_timer",
    "destroy_guard_condition",
    "destroy_rate",
    "declare_parameter",
    "declare_parameters",
    "undeclare_parameter",
    "has_parameter",
    "get_parameter",
    "get_parameter_or",
    "get_parameters",
    "get_parameters_by_prefix",
    "set_parameters",
    "set_parameters_atomically",
    "describe_parameter",
    "describe_parameters",
    "set_descriptor",
    "add_on_set_parameters_callback",
    "remove_on_set_parameters_callback",
    "resolve_topic_name",
    "resolve_service_name",
    "get_topic_names_and_types",
    "get_service_names_and_types",
    "get_node_names",
    "get_node_names_and_namespaces",
    "count_publishers",
    "count_subscribers",
    "count_clients",
    "count_services",
    "get_publishers_info_by_topic",
    "get_subscriptions_info_by_topic",
    "wait_for_node",
    "destroy_node",
}
OVERRIDES_ALLOWED = {"destroy_node"}


def _base_name(base):
    if isinstance(base, ast.Attribute):
        return base.attr
    return base.id if isinstance(base, ast.Name) else ""


def _targets(node):
    """The expressions an assignment-like statement writes to."""
    if isinstance(node, ast.Assign):
        found = list(node.targets)
    elif isinstance(node, ast.AnnAssign | ast.AugAssign):
        found = [node.target]
    elif isinstance(node, ast.For | ast.AsyncFor):
        found = [node.target]
    elif isinstance(node, ast.With | ast.AsyncWith):
        found = [i.optional_vars for i in node.items if i.optional_vars is not None]
    else:
        return
    while found:
        target = found.pop()
        if isinstance(target, ast.Tuple | ast.List):
            found.extend(target.elts)
        elif isinstance(target, ast.Starred):
            found.append(target.value)
        else:
            yield target


def _is_self(node):
    return isinstance(node, ast.Name) and node.id == "self"


def _literal(call, index):
    """The string written as argument `index` of a call, or None."""
    if len(call.args) > index and isinstance(call.args[index], ast.Constant):
        return call.args[index].value if isinstance(call.args[index].value, str) else None
    return None


def _self_names(function):
    """The names assigned on self in a method (nested functions included): self.<name> = ...,
    setattr(self, "<name>", ...) and self.__dict__.setdefault("<name>", ...)."""
    for node in ast.walk(function):
        for target in _targets(node):
            if isinstance(target, ast.Attribute) and _is_self(target.value):
                yield target.attr, target.lineno
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Name) and func.id == "setattr" and node.args:
            name = _literal(node, 1) if _is_self(node.args[0]) else None
        elif isinstance(func, ast.Attribute) and func.attr in ("setdefault", "update", "pop"):
            held = func.value
            is_dict = isinstance(held, ast.Attribute) and held.attr == "__dict__"
            name = _literal(node, 0) if is_dict and _is_self(held.value) else None
        else:
            name = None
        if name:
            yield name, node.lineno


def class_problems(cls):
    """(line, message) for each Node member that the class body replaces."""
    found = []
    taken = NODE_DATA | NODE_METHODS
    for item in cls.body:
        if isinstance(item, ast.FunctionDef | ast.AsyncFunctionDef):
            if item.name in NODE_DATA:
                found.append((item.lineno, f"defines {item.name}, a member of Node"))
            for name, line in _self_names(item):
                if name in taken:
                    found.append((line, f"assigns self.{name}, a member of Node"))
        else:
            for target in _targets(item):
                if isinstance(target, ast.Name) and target.id in taken:
                    found.append((item.lineno, f"sets {target.id}, a member of Node"))
    return found


def node_classes(trees):
    """(path, ClassDef) of every class that derives from Node, however many classes between.

    trees: path -> parsed module. A base is found by its name, so two classes of one name in
    different files count as one, which can only make the rule stricter.
    """
    classes = [(path, c) for path, tree in trees.items() for c in ast.walk(tree)]
    classes = [(path, c) for path, c in classes if isinstance(c, ast.ClassDef)]
    known = set(NODE_BASES)
    grew = True
    while grew:
        grew = False
        for _, cls in classes:
            bases = {_base_name(b) for b in cls.bases}
            if cls.name not in known and bases & known:
                known.add(cls.name)
                grew = True
    return [(path, c) for path, c in classes if c.name not in NODE_BASES and c.name in known]


def parse(root):
    """path -> parsed module, for each Python file of src that is ours."""
    src = root / "src"
    trees = {}
    for path in sorted(src.rglob("*.py")):
        if NOT_OURS & set(path.relative_to(src).parts):
            continue
        try:
            trees[path] = ast.parse(path.read_text(encoding="utf-8"))
        except (SyntaxError, UnicodeDecodeError):
            continue
    return trees


def problems(root):
    """One line per Node member that a node class of the repository replaces."""
    errors = []
    for path, cls in node_classes(parse(root)):
        for line, text in class_problems(cls):
            if text.startswith("defines") or text.split()[1] not in OVERRIDES_ALLOWED:
                errors.append(f"{path.relative_to(root)}:{line}: {cls.name} {text}")
    return errors


def main():
    errors = problems(REPO)
    for e in errors:
        print("node_member_check:", e)
    print(f"node_member_check: {len(errors)} problems")
    if errors:
        print("fix: rename the attribute, a Node member of that name is used by rclpy itself")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
