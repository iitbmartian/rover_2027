#!/usr/bin/env python3
"""The dependency image: its inputs, their hash, its build context and the image a CI job uses.

usage: ci_image.py hash
       ci_image.py context DIR
       ci_image.py choose REPOSITORY_IMAGE      prints image=... and kind=image|base

The inputs are docker/, deps/, every package.xml, tools/config.yaml (the setup lists) and
tools/debs.py. The context holds them alone, so a source change never rebuilds the image.
"""

import hashlib
import shutil
import subprocess
import sys
from pathlib import Path

import yaml

BASE = "ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c"
CONFIG = "tools/config.yaml"
DEBS = "tools/debs.py"


def is_input(path):
    named = path in (CONFIG, DEBS) or path.endswith("package.xml")
    return path.startswith(("docker/", "deps/")) or named


def inputs(files):
    return sorted(p for p in files if is_input(p))


def setup_lists(repo):
    return yaml.safe_load((Path(repo) / CONFIG).read_text(encoding="utf-8"))["setup"]


def apt_list(repo):
    return "".join(f"{name}\n" for name in setup_lists(repo)["apt"]).encode()


def debs_list(repo):
    return yaml.safe_dump({"setup": {"debs": setup_lists(repo)["debs"]}}).encode()


def content(repo, path):
    """What counts of an input, line endings made LF: of tools/config.yaml the apt and debs lists
    alone, as the image holds nothing else of it."""
    if path == CONFIG:
        return apt_list(repo) + debs_list(repo)
    return (Path(repo) / path).read_bytes().replace(b"\r\n", b"\n")


def input_hash(repo, files):
    """Twelve hex digits over the paths and contents of the inputs, line endings made LF."""
    digest = hashlib.sha256()
    for path in inputs(files):
        digest.update(path.encode() + b"\0")
        digest.update(content(repo, path) + b"\0")
    return digest.hexdigest()[:12]


def write_context(repo, files, out):
    """Build context: apt.txt, debs.py, debs.yaml, deps/ and manifests/<path>/package.xml."""
    out = Path(out)
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    (out / "apt.txt").write_bytes(apt_list(repo))  # LF on Windows too: apt reads a CR as a name
    (out / "debs.yaml").write_bytes(debs_list(repo))
    (out / "debs.py").write_bytes(content(repo, DEBS))
    (out / "deps").mkdir()
    for path in inputs(files):
        if path.startswith("docker/") or path in (CONFIG, DEBS):
            continue
        target = out / ("manifests/" + path if path.endswith("package.xml") else path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content(repo, path))
    return out


def choose(name, tag, exists):
    """The published image when it exists, else the base image, on which the job runs setup."""
    ref = f"{name}:{tag}"
    return (ref, "image") if exists(ref) else (BASE, "base")


def published(ref):
    found = subprocess.run(["docker", "manifest", "inspect", ref], capture_output=True)
    return found.returncode == 0


def tracked(repo):
    listed = subprocess.run(
        ["git", "-C", str(repo), "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        capture_output=True,
        check=True,
    ).stdout
    return [p for p in listed.decode().split("\0") if p and (Path(repo) / p).is_file()]


def main(argv):
    repo = Path(__file__).resolve().parents[1]
    files = tracked(repo)
    if argv[:1] == ["hash"]:
        print(input_hash(repo, files))
    elif argv[:1] == ["context"] and len(argv) == 2:
        print(write_context(repo, files, argv[1]))
    elif argv[:1] == ["choose"] and len(argv) == 2:
        image, kind = choose(argv[1], input_hash(repo, files), published)
        print(f"image={image}\nkind={kind}")
    else:
        sys.exit(__doc__)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
