#!/usr/bin/env python3
"""Run checks on a copy of the working tree inside a ROS 2 Jazzy container.

usage: in_jazzy.py setup
       in_jazzy.py sync
       in_jazzy.py run [--base TREE --without FILE ...] [--fetch PATH ...] -- COMMAND ...
       in_jazzy.py ladder [--topic NAME] [--clean] [--sim] [--packages NAME ...]
       in_jazzy.py diff BASE [--name-only] [--topic NAME]

The sources are only read. Files travel as a tar stream into the volume `rover-jazzy`, with the line
endings and modes git records. Ladder results go to the git-ignored test-results/evidence/.
`run --fetch` copies the files the command wrote under those paths back to the checkout.
Exit status 3 means "not run".
"""

import argparse
import hashlib
import io
import os
import re
import shutil
import subprocess
import sys
import tarfile
import time
from pathlib import Path

from output_fetch import OutputFetch

SCRIPTS = Path(__file__).resolve().parent
VOLUME = "rover-jazzy"
TOOLS_IMAGE = "rover-jazzy:tools"
SETUP_NAME = "rover-setup"
FREE_GB = 8  # the dependency image and the build cache
NOT_RUN = 3

# One lock for the copy and the command, so runs from several sessions take turns.
PRELUDE = """set -e
mkdir -p /cache; exec 9>/cache/lock; flock 9
rm -rf /cache/stage; mkdir -p /cache/stage /cache/ws
tar --warning=no-timestamp -xf - -C /cache/stage
bash /cache/stage/scripts/merge.sh > /cache/tree
cd /cache/ws; echo "tree $(cat /cache/tree)" >&2
"""


def not_run(reason):
    print(f"not run: {reason}", file=sys.stderr)
    sys.exit(NOT_RUN)


def git(repo, *args):
    env = {**os.environ, "GIT_OPTIONAL_LOCKS": "0"}
    command = ["git", "-c", "core.quotepath=off", "-C", str(repo), *args]
    return subprocess.run(command, capture_output=True, check=True, env=env).stdout


def find_repo():
    try:
        return Path(git(Path.cwd(), "rev-parse", "--show-toplevel").decode().strip())
    except (OSError, subprocess.CalledProcessError):
        not_run("start inside a git checkout, with git on the path")


def records(data):
    return [item.decode("utf-8", "surrogateescape") for item in data.split(b"\0") if item]


def file_list(repo):
    """Paths in the working tree that git tracks or would add."""
    listed = records(git(repo, "ls-files", "-z", "--cached", "--others", "--exclude-standard"))
    return sorted({path for path in listed if (repo / path).is_file()})


def crlf_paths(repo):
    """Files that are CRLF on disk only because of the checkout."""
    found = set()
    for line in records(
        git(repo, "ls-files", "-z", "--eol", "--cached", "--others", "--exclude-standard")
    ):
        info, path = line.split("\t", 1)
        index, tree = info.split()[:2]
        if tree == "w/crlf" and index != "i/crlf":
            found.add(path)
    return found


def executables(repo):
    staged = records(git(repo, "ls-files", "-z", "-s"))
    return {line.split("\t", 1)[1] for line in staged if line.startswith("100755")}


def add_bytes(tar, name, data, mode=0o644):
    info = tarfile.TarInfo(name)
    info.size, info.mode, info.mtime = len(data), mode, int(time.time())
    tar.addfile(info, io.BytesIO(data))


def write_tar(repo, stream):
    if not (repo / ".git").is_dir():
        not_run("this checkout is a linked worktree; use the main clone")
    files, crlf, runnable = file_list(repo), crlf_paths(repo), executables(repo)
    with tarfile.open(fileobj=stream, mode="w|", format=tarfile.PAX_FORMAT) as tar:
        for path in files:
            data = (repo / path).read_bytes()
            data = data.replace(b"\r\n", b"\n") if path in crlf else data
            add_bytes(tar, f"tree/{path}", data, 0o755 if path in runnable else 0o644)
        manifest = b"".join(p.encode("utf-8", "surrogateescape") + b"\0" for p in files)
        add_bytes(tar, "manifest", manifest)
        for script in ("merge.sh", "run_checks.sh"):
            add_bytes(
                tar, f"scripts/{script}", (SCRIPTS / script).read_bytes().replace(b"\r\n", b"\n")
            )
        tar.add(repo / ".git", "git", filter=git_member)


def git_member(info):
    parts = info.name.split("/")
    skipped = parts[1:2] in (["lfs"], ["hooks"], ["worktrees"]) or info.name.endswith(".lock")
    return None if skipped else info


def docker(*args, **kwargs):
    try:
        return subprocess.run(["docker", *args], **kwargs)
    except OSError:
        not_run("Docker is not installed")


def exists(kind, name):
    return docker(kind, "inspect", name, capture_output=True).returncode == 0


def need_docker():
    if docker("version", capture_output=True).returncode != 0:
        not_run("Docker is not answering; start it")


def base_image(repo):
    """The container image of the CI test job."""
    workflow = (repo / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
    found = re.search(r"^\s*image:\s*(\S+)", workflow, re.MULTILINE)
    if not found:
        not_run("ci.yml names no container image")
    return found.group(1)


def image_tag(repo):
    """The dependency image, keyed by everything that decides what setup installs."""
    inputs = [
        p
        for p in file_list(repo)
        if p.endswith("package.xml") or p.startswith(("deps/", "cli/")) or p == "rover"
    ]
    digest = hashlib.sha256(base_image(repo).encode())
    for path in [repo / p for p in inputs] + [SCRIPTS / "Dockerfile"]:
        digest.update(path.read_bytes().replace(b"\r\n", b"\n"))
    return f"rover-jazzy:{digest.hexdigest()[:12]}"


def ready_image(repo, chosen):
    need_docker()
    image = chosen or image_tag(repo)
    if not exists("image", image):
        not_run(f"image {image} is missing; run `in_jazzy.py setup`")
    return image


def in_copy(repo, image, script, args=(), options=(), stdout=None):
    """Copy the tree into the volume, then run a bash script there. Returns (status, stdout)."""
    command = ["docker", "run", "--rm", "-i", "--init", "-v", f"{VOLUME}:/cache", *options]
    command += [
        "-e",
        "PRE_COMMIT_HOME=/cache/pre-commit",
        image,
        "bash",
        "-c",
        PRELUDE + script,
        "in_jazzy",
        *args,
    ]
    process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=stdout)
    try:
        write_tar(repo, process.stdin)
        process.stdin.close()
    except (BrokenPipeError, OSError) as error:
        print(f"copy interrupted: {error}", file=sys.stderr)
        process.kill()
    output = process.stdout.read() if stdout else b""
    return process.wait(), output


def setup(repo, a):
    need_docker()
    image = image_tag(repo)
    filled = [
        "run",
        "--rm",
        "-v",
        f"{VOLUME}:/cache",
        image,
        "test",
        "-d",
        "/cache/ws/src/third_party",
    ]
    if exists("image", image) and docker(*filled, capture_output=True).returncode == 0:
        print(f"ready: {image}")
        return 0
    free = shutil.disk_usage(Path.home()).free / 1e9
    if free < FREE_GB:
        not_run(f"{free:.1f} GB free, setup needs {FREE_GB} GB; free space first")
    if exists("container", SETUP_NAME):
        not_run(f"a container named {SETUP_NAME} exists; another setup may be running")
    build = ["build", "--build-arg", f"BASE={base_image(repo)}", "-t", TOOLS_IMAGE, str(SCRIPTS)]
    if docker(*build).returncode != 0:
        return 1
    install = "./rover setup --ci && pipx install pre-commit"
    command = ["docker", "run", "-i", "--name", SETUP_NAME, "-v", f"{VOLUME}:/cache", TOOLS_IMAGE]
    process = subprocess.Popen([*command, "bash", "-c", PRELUDE + install], stdin=subprocess.PIPE)
    try:
        write_tar(repo, process.stdin)
        process.stdin.close()
        code = process.wait()
        if code == 0:
            code = docker("commit", SETUP_NAME, image).returncode
    finally:
        docker("rm", "-f", SETUP_NAME, capture_output=True)
    return code


def sync(repo, a):
    code, _ = in_copy(repo, ready_image(repo, a.image), "cat /cache/tree")
    return code


def run(repo, a):
    command = a.command[1:] if a.command[:1] == ["--"] else a.command
    if not command:
        sys.exit("give a command after --")
    if a.without and not a.base:
        sys.exit("--without needs --base TREE")
    # Restored paths join the manifest, so the next copy removes or rewrites them.
    script = """base=$1; count=$2; shift 2
for ((i = 0; i < count; i++)); do
  path=$1; shift
  git cat-file -e "$base^{tree}"
  if git cat-file -e "$base:$path" 2>/dev/null; then
    mkdir -p "$(dirname "$path")"; git cat-file --filters "$base:$path" > "$path"
    printf '%s\\0' "$path" >> /cache/manifest
  else
    git cat-file -e "$(cat /cache/tree):$path"; rm -f -- "$path"
  fi
  echo "restored to base: $path" >&2
done
exec "$@"
"""
    without = [p.replace("\\", "/") for p in a.without]
    image = ready_image(repo, a.image)
    fetch = OutputFetch(repo, a.fetch, a.host_variable)
    args = [a.base or "-", str(len(without)), *without, *fetch.wrap(command)]
    code, _ = in_copy(repo, image, script, args, ["--cap-add", "NET_ADMIN", *fetch.options()])
    return code


def evidence_dir(repo, topic):
    folder = repo / "test-results" / "evidence" / topic
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def ladder(repo, a):
    image = ready_image(repo, a.image)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    out = evidence_dir(repo, a.topic) / stamp
    out.mkdir()
    flags = (["--clean"] if a.clean else []) + (["--sim"] if a.sim else [])
    flags += ["--packages", *a.packages] if a.packages else []
    options = ["--cap-add", "NET_ADMIN", "-v", f"{out}:/out", "-e", f"ROVER_IMAGE={image}"]
    options += ["-e", "ROVER_COPY=1"]
    code, _ = in_copy(
        repo, image, 'exec bash /cache/stage/scripts/run_checks.sh "$@"', flags, options
    )
    tree = out / "tree"
    if tree.exists():
        named = out.with_name(f"{stamp}-{tree.read_text().strip()[:7]}")
        tree.unlink()
        out = out.rename(named)
    print(f"evidence: {out}")
    return code


def diff(repo, a):
    flag = "--name-status" if a.name_only else "--binary"
    script = f'git diff {flag} "$1" "$(cat /cache/tree)" -- . ":(exclude)docs/plans"'
    image = ready_image(repo, a.image)
    code, output = in_copy(repo, image, script, [a.base], stdout=subprocess.PIPE)
    if code == 0 and a.topic:
        target = evidence_dir(repo, a.topic) / ("changed.txt" if a.name_only else "diff.patch")
        target.write_bytes(output)
        print(target)
    elif code == 0:
        sys.stdout.buffer.write(output)
    return code


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--image", help="use this image in place of the dependency image")
    commands = ap.add_subparsers(dest="name", required=True)
    commands.add_parser("setup").set_defaults(handler=setup)
    commands.add_parser("sync").set_defaults(handler=sync)
    r = commands.add_parser("run")
    r.add_argument("--base")
    r.add_argument("--without", nargs="+", default=[])
    r.add_argument("--fetch", nargs="+", default=[], help="paths whose new files come back")
    r.add_argument("--host-variable", help="environment variable that names the host checkout")
    r.add_argument("command", nargs=argparse.REMAINDER)
    r.set_defaults(handler=run)
    la = commands.add_parser("ladder")
    la.add_argument("--topic", default="adhoc")
    la.add_argument(
        "--clean", action="store_true", help="remove build/ and install/ first, as CI starts empty"
    )
    la.add_argument("--sim", action="store_true")
    la.add_argument("--packages", nargs="+")
    la.set_defaults(handler=ladder)
    d = commands.add_parser("diff")
    d.add_argument("base")
    d.add_argument("--name-only", action="store_true")
    d.add_argument("--topic", help="write into this evidence folder")
    d.set_defaults(handler=diff)
    # the container command follows the separator, options and all
    argv = sys.argv[1:]
    split = argv.index("--") if "--" in argv else len(argv)
    args = ap.parse_args(argv[:split])
    if split < len(argv):
        args.command = argv[split + 1 :]
    return args.handler(find_repo(), args)


if __name__ == "__main__":
    sys.exit(main())
