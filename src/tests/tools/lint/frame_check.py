#!/usr/bin/env python3
"""Compare the repository with the expected frame tree of src/tests/ros2/frames.yaml.

- The links and joints of the rover model match the tree.
- A frame name in a settings file, a contract, a launch file or the model is one of the tree.
- Each frame has one parent, the tree has no loop, and each target's frames hang from one root.
"""

import ast
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from contract_check import source_files

REPO = Path(__file__).resolve().parents[4]
sys.path.append(str(REPO / "src" / "tests" / "support" / "rover_test_utils" / "rover_test_utils"))
from frames import MODEL_OWNER, FrameTree, tree_problems  # noqa: E402

TREE = "src/tests/ros2/frames.yaml"
URDF = "src/description/rover_description/urdf"
FLAGS = ("--frame-id", "--child-frame-id")  # of static_transform_publisher


class FrameCheck:
    def __init__(self, root):
        self._root = Path(root)

    def problems(self):
        try:
            tree = FrameTree.load(self._root / TREE)
        except ValueError as error:
            return [f"{TREE}: {error}"]
        return self._tree_problems(tree) + self._model_problems(tree) + self._name_problems(tree)

    def _tree_problems(self, tree):
        edges = [(f.parent, f.child) for f in tree.frames.values()]
        found = [f"{TREE}: {p}" for p in tree_problems(edges) if p.startswith("loop")]
        for name in tree.targets:
            wanted = [(f.parent, f.child) for f in tree.target(name).values()]
            split = tree_problems(wanted) if wanted else []
            if tree.known_split(name) is None:
                found += [f"{TREE}: target {name}: {p}" for p in split]
            elif not split:
                found.append(f"{TREE}: target {name}: one tree now, remove known_split")
        return found

    def _xacros(self):
        for path in sorted((self._root / URDF).glob("*.xacro")):
            yield path.relative_to(self._root).as_posix(), ET.parse(path).getroot()

    def _model_problems(self, tree):
        links, joints, found = set(), {}, []
        for _, robot in self._xacros():
            links |= {link.get("name") for link in robot.iter("link") if link.get("name")}
            for joint in robot.iter("joint"):
                parent, child = joint.find("parent"), joint.find("child")
                if parent is None or child is None:
                    continue  # a ros2_control or plugin entry that names a joint
                name = child.get("link")
                if name in joints:
                    found.append(f"{name}: the URDF gives it two parents")
                kind = "static" if joint.get("type") == "fixed" else "moving"
                joints[name] = (parent.get("link"), kind)
        found += [f"link {n}: not in {TREE}" for n in sorted(links - tree.names)]
        for child, (parent, kind) in sorted(joints.items()):
            frame = tree.frames.get(child)
            if frame is None:
                continue  # reported as a link that is not in the tree
            if frame.parent != parent:
                found.append(f"{child}: URDF parent {parent}, {TREE} says {frame.parent}")
            if frame.kind != kind:
                found.append(f"{child}: URDF joint is {kind}, {TREE} says {frame.kind}")
            if frame.owners != (MODEL_OWNER,):
                found.append(f"{child}: a URDF joint, so its owner is {MODEL_OWNER}")
        modelled = {c for c, f in tree.frames.items() if MODEL_OWNER in f.owners}
        missing = sorted(modelled - set(joints))
        found += [f"{child}: not in the URDF as a joint" for child in missing]
        return found

    def _name_problems(self, tree):
        return [
            f"{path}: frame {name} is not in {TREE}"
            for path, name in self._used_names()
            if name.lstrip("/") and name.lstrip("/") not in tree.names
        ]

    def _used_names(self):
        for pattern in ("config/*.yaml", "contract.yaml"):
            for path in source_files(self._root, pattern):
                data = yaml.safe_load(path.read_text(encoding="utf-8"))
                where = path.relative_to(self._root).as_posix()
                yield from ((where, name) for name in self._yaml_names(data))
        for path in source_files(self._root, "launch/*.py"):
            where = path.relative_to(self._root).as_posix()
            module = ast.parse(path.read_text(encoding="utf-8"))
            yield from ((where, name) for name in self._python_names(module))
        for where, robot in self._xacros():
            for element in robot.iter():
                if self._is_frame_key(element.tag) and element.text:
                    yield where, element.text.strip()

    @staticmethod
    def _is_frame_key(key):
        return isinstance(key, str) and key.endswith(("frame", "frame_id"))

    def _yaml_names(self, data):
        if isinstance(data, dict):
            for key, value in data.items():
                if self._is_frame_key(key) and isinstance(value, str) and "*" not in value:
                    yield value  # a name with * is a topic pattern, no frame
                yield from self._yaml_names(value)
        elif isinstance(data, list):
            for value in data:
                yield from self._yaml_names(value)

    def _python_names(self, module):
        """Names given as a dict value, a keyword argument or a static publisher's flag."""
        for node in ast.walk(module):
            pairs = []
            if isinstance(node, ast.Dict):
                keys = [getattr(key, "value", None) for key in node.keys]
                pairs = list(zip(keys, node.values, strict=True))
            elif isinstance(node, ast.Call):
                pairs = [(k.arg, k.value) for k in node.keywords]
            elif isinstance(node, ast.List | ast.Tuple):
                pairs = [
                    ("frame", after)
                    for before, after in zip(node.elts, node.elts[1:], strict=False)
                    if getattr(before, "value", None) in FLAGS
                ]
            for key, value in pairs:
                text = getattr(value, "value", None)
                if self._is_frame_key(key) and isinstance(text, str):
                    yield text


def main():
    errors = FrameCheck(REPO).problems()
    for e in errors:
        print("frame_check:", e)
    print(f"frame_check: {len(errors)} problems")
    if errors:
        print(f"fix: correct the name or the model, or change {TREE} with the code that moves it")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
