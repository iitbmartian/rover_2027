#!/usr/bin/env python3
"""Run one test layer over the packages, with junit files and a summary table.

usage: run_layer.py <unit|ros|rostest|system|ros2|sim> [--packages NAME ...] [--cov] [--graph]
                    [--jobs N]

unit, ros2 and sim are the folders of src/tests; ros and rostest are the two markers of ros2.
system is src/tests/ros2/system, which ros2 includes: a suite runs when --packages names one of
the packages its expectations.yaml lists.
A failed test is run once more and listed as retried. A package that has tests of the layer and
runs none of them fails. Needs the workspace sourced. Results go to test-results/ and, in CI, to
the job summary. --cov records coverage, child processes included. --graph watches the node graph
of each launch test and reports ends that cannot talk. `rover test sim --report` writes the
report of a simulator run from the junit files.
The ros layer runs several suites at once, each in its own ROS domain. Those on the virtual CAN
bus take turns, and launch tests run alone, since they judge timing. --jobs 1: one at a time.
"""

import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lint"))

REPO = Path(__file__).resolve().parents[4]
TESTS = REPO / "src" / "tests"
HERE = Path(__file__).resolve().parent
RESULTS = REPO / "test-results"
COVERAGE = RESULTS / "coverage"
ON_THE_BUS = re.compile(r"\b(require_bus|vcan0|firmware_boards)\b")
MOST_JOBS = 3  # suites at once: each starts several nodes, and a starved node fails its test
FIRST_DOMAIN = 40
NO_TESTS = 5  # pytest exit code when nothing matched the marker
# placo comes from pip with a numpy that the scipy and matplotlib of Ubuntu cannot load: only the
# suites that need it get the folder ROVER_PLACO_PATH names
PLACO_SUITES = ("rover_arm_control", "rover_arm_kinematics")
STAGES = {
    "unit": ("unit", ["unit"]),
    "ros": ("ros2", ["ros"]),
    "rostest": ("ros2", ["rostest"]),
    "ros2": ("ros2", ["ros", "rostest"]),
    "system": (None, ["rostest"]),  # the system suites alone
    "sim": ("sim", ["sim"]),
}


@dataclass(frozen=True)
class Result:
    code: int
    passed: int
    failed: list
    skipped: int
    retried: list


def suites(folder, repo=REPO):
    """Name of the tested package -> the folder with its tests of this layer."""
    src, tests = repo / "src", repo / "src" / "tests"
    found = {}
    for xml in sorted(src.glob("**/package.xml")):
        pkg = xml.parent
        if (pkg / "COLCON_IGNORE").exists():
            continue
        # a package inside src/tests (rover_fakes) has its suite at <layer>/support/<name>
        base = next((b for b in (tests, src) if b in pkg.parents), repo)
        suite = tests / folder / pkg.relative_to(base)
        if suite.is_dir():
            found[ET.parse(xml).getroot().findtext("name").strip()] = suite
    own = tests / "support" / "rover_test_utils" / "test"
    if folder != "sim" and own.is_dir():
        found["rover_test_utils"] = own
    return found


def system_suites(tests=TESTS):
    """system_<name> -> (folder of the suite, packages whose change selects it)."""
    found = {}
    for file in sorted((tests / "ros2" / "system").glob("*/expectations.yaml")):
        packages = yaml.safe_load(file.read_text(encoding="utf-8"))["packages"]
        found[f"system_{file.parent.name}"] = (file.parent, set(packages))
    return found


def selected(layer, folder, packages):
    """(name, suite folder) of what this run covers; packages None or empty: everything."""
    for name, suite in suites(folder).items() if folder else []:
        if not packages or name in packages:
            yield name, suite
    if layer not in ("system", "ros2"):
        return
    for name, (suite, uses) in system_suites().items():
        if not packages or uses & set(packages):
            yield name, suite


def files_of(suite, marker):
    pattern = re.compile(rf"pytest\.mark\.{marker}\b")
    return [p for p in sorted(suite.rglob("test_*.py")) if pattern.search(p.read_text("utf-8"))]


def expects(suite, markers):
    return any(files_of(suite, m) for m in markers)


def verdict(expected, ran, failed, skipped, code):
    """The row of a package, or None when the layer holds no test of it."""
    if failed or code not in (0, NO_TESTS):
        return "FAILED"
    if expected and ran == 0:
        return "FAILED: no test ran"
    return "ok" if ran or skipped else None


def without_bus(name, row, passed, skipped):
    """A system suite whose tests were all skipped for the bus is reported, not failed: with
    BUS_TESTS_REQUIRED=1 its tests fail instead of skipping."""
    if name.startswith("system_") and row == "FAILED: no test ran" and skipped and not passed:
        if os.environ.get("BUS_TESTS_REQUIRED") != "1":
            return "skipped: no vcan0"
    return row


def with_retry(run):
    """run(retry) -> (code, passed, failed names, skipped). A failed run is tried once more."""
    code, passed, failed, skipped = run(False)
    if code in (0, NO_TESTS):
        return Result(code, passed, failed, skipped, [])
    again, more, still, _ = run(True)
    if again == NO_TESTS:  # the retry selected nothing, the failure stands
        return Result(code, passed, failed, skipped, [])
    return Result(again, passed + more, still, skipped, failed or ["collection or session"])


def read_junit(junit):
    """(passed, failed names, skipped) of a junit file."""
    if not junit.exists():
        return 0, [], 0
    passed, failed, skipped = 0, [], 0
    for case in ET.parse(junit).getroot().iter("testcase"):
        if case.find("failure") is not None or case.find("error") is not None:
            failed.append(f"{case.get('classname')}::{case.get('name')}")
        elif case.find("skipped") is not None:
            skipped += 1
        else:
            passed += 1
    return passed, failed, skipped


def coverage_env():
    """Environment in which every Python process, children included, records coverage."""
    COVERAGE.mkdir(parents=True, exist_ok=True)
    path = os.environ.get("PYTHONPATH", "")
    return {
        "PYTHONPATH": str(HERE / "covhook") + (os.pathsep + path if path else ""),
        "COVERAGE_PROCESS_START": str(HERE / "coveragerc"),
        # the default tracer more than doubles the CPU of a drive stack, and its loops then run late
        "COVERAGE_CORE": os.environ.get("COVERAGE_CORE", "sysmon"),
        "ROVER_COVERAGE_DIR": str(COVERAGE),
        "ROVER_REPO": str(REPO),
    }


def suite_env(name, env):
    """The environment of one suite: with placo ahead of the system's packages where it needs it."""
    placo = os.environ.get("ROVER_PLACO_PATH")
    if not placo or name not in PLACO_SUITES:
        return env
    path = env.get("PYTHONPATH", "")
    return {**env, "PYTHONPATH": placo + (os.pathsep + path if path else "")}


def execute(cmd, suite, env, whole):
    """The exit code. whole: print the output in one piece at the end, for suites side by side."""
    if not whole:
        return subprocess.run(cmd, cwd=suite, env=env).returncode
    done = subprocess.run(
        cmd, cwd=suite, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    print(f"\n=== {Path(suite).name}\n{done.stdout}", end="", flush=True)
    return done.returncode


def run_pytest(suite, target, marker, tag, env, whole=False):
    junit = RESULTS / f"{tag}.xml"
    cache = RESULTS / "cache" / tag
    shutil.rmtree(cache, ignore_errors=True)

    def run(retry):
        out = junit.with_name(f"{tag}-retry.xml") if retry else junit
        out.unlink(missing_ok=True)
        cmd = [sys.executable, "-m", "pytest", str(target), "-m", marker, "-q", "-rs"]
        cmd += ["-o", f"cache_dir={cache}", f"--junitxml={out}"]
        cmd += ["--last-failed", "--last-failed-no-failures", "none"] if retry else []
        code = execute(cmd, suite, env, whole)
        return (code, *read_junit(out))

    return with_retry(run)


def watched(suite, file, tag, env, domain):
    """One launch test file with the graph watcher in its ROS domain. Report only."""
    env = {**env, "ROS_DOMAIN_ID": str(domain), "ROS_LOCALHOST_ONLY": "1"}
    out = RESULTS / f"{tag}-graph.json"
    out.unlink(missing_ok=True)
    command = [sys.executable, str(HERE / "graph_watch.py"), "--out", str(out)]
    watcher = subprocess.Popen(command, env=env)
    try:
        result = run_pytest(suite, file, "rostest", tag, env)
    finally:
        watcher.send_signal(signal.SIGINT)
        try:
            watcher.wait(timeout=10)
        except subprocess.TimeoutExpired:
            watcher.kill()
    return result, json.loads(out.read_text()) if out.exists() else None


def run_marker(name, suite, marker, a, env, graphs):
    files = files_of(suite, marker)
    if not (marker == "rostest" and a.graph and files):
        print(f"\n=== {name} ({marker})", flush=True)
        return [run_pytest(suite, suite, marker, f"{name}-{marker}", env)]
    results = []
    for file in files:
        print(f"\n=== {name} ({marker}) {file.name}", flush=True)
        tag = f"{name}-{marker}-{file.stem}"
        result, seen = watched(suite, file, tag, env, 40 + len(graphs) % 50)
        graphs.append((f"{name}/{file.name}", seen))
        results.append(result)
    return results


def on_the_bus(suite):
    """The suite uses vcan0, which every process of this machine shares."""
    return any(ON_THE_BUS.search(p.read_text("utf-8")) for p in suite.rglob("test_*.py"))


def side_by_side(chosen, run, jobs):
    """run(name, suite, domain) of every suite, in the order of chosen. At most jobs at once, and
    one on the bus at a time."""
    bus = threading.Lock()
    numbered = [(name, suite, FIRST_DOMAIN + n) for n, (name, suite) in enumerate(chosen)]

    def one(item):
        return run(*item)

    def in_turn(items):
        with bus:
            return [one(item) for item in items]

    waiting = [item for item in numbered if on_the_bus(item[1])]
    free = [item for item in numbered if item not in waiting]
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        # the bus suites are one task, the longest, so it starts first
        serial = pool.submit(in_turn, waiting)
        others = [pool.submit(one, item) for item in free]
        done = dict(zip((i[0] for i in waiting), serial.result(), strict=True))
        done |= {item[0]: task.result() for item, task in zip(free, others, strict=True)}
    return [done[name] for name, _ in chosen]


def run_ros_suite(name, suite, env, domain):
    """The row and retries of one suite that runs beside others."""
    env = {**suite_env(name, env), "ROS_DOMAIN_ID": str(domain), "ROS_LOCALHOST_ONLY": "1"}
    return summed(name, suite, ["ros"], [run_pytest(suite, suite, "ros", f"{name}-ros", env, True)])


def run_package(name, suite, markers, a, env, graphs):
    env = suite_env(name, env)
    results = [r for m in markers for r in run_marker(name, suite, m, a, env, graphs)]
    return summed(name, suite, markers, results)


def summed(name, suite, markers, results):
    """(row of the table, retried tests) of one package."""
    passed = sum(r.passed for r in results)
    failed = [f for r in results for f in r.failed]
    skipped = sum(r.skipped for r in results)
    bad = [r.code for r in results if r.code not in (0, NO_TESTS)]
    row = verdict(
        expects(suite, markers), passed + len(failed), failed, skipped, bad[0] if bad else 0
    )
    row = without_bus(name, row, passed, skipped)
    retried = [f"{name}: {t}" for r in results for t in r.retried]
    return (name, passed, len(failed), skipped, row), retried


def graph_lines(graphs):
    if not graphs:
        return []
    lines = ["", "### node graph of the launch tests (report only)", ""]
    for name, seen in graphs:
        if seen is None:
            lines.append(f"- {name}: no graph recorded")
            continue
        counts = (len(seen[key]) for key in ("nodes", "topics", "problems"))
        lines.append("- {}: {} nodes, {} topics, {} problems".format(name, *counts))
        lines += [f"  - {p}" for p in seen["problems"]]
    return lines


def table(layer, rows, retried, graphs):
    lines = [f"### {layer} tests", ""]
    lines += ["| package | passed | failed | skipped | |", "|---|---|---|---|---|"]
    lines += [f"| {n} | {p} | {b} | {s} | {r} |" for n, p, b, s, r in rows]
    if retried:
        lines += ["", "Retried once after a failure (flaky when the row above is ok):", ""]
        lines += [f"- {t}" for t in retried]
    return "\n".join(lines + graph_lines(graphs))


def arguments():
    ap = argparse.ArgumentParser()
    ap.add_argument("layer", choices=list(STAGES))
    ap.add_argument("--packages", nargs="*", help="only these packages")
    ap.add_argument("--cov", action="store_true", help="record coverage")
    ap.add_argument("--graph", action="store_true", help="watch the graph of each launch test")
    ap.add_argument("--jobs", type=int, help=f"ros: suites at once, at most {MOST_JOBS} by default")
    return ap.parse_args()


def main():
    a = arguments()
    RESULTS.mkdir(exist_ok=True)
    folder, markers = STAGES[a.layer]
    env = {**os.environ, **(coverage_env() if a.cov else {})}
    if a.layer == "sim":
        env["ROVER_SIM"] = "1"
    rows, retried, graphs = [], [], []
    # a folder of gtests alone has no test_*.py
    chosen = [s for s in selected(a.layer, folder, a.packages) if any(s[1].rglob("test_*.py"))]
    jobs = a.jobs or max(1, min(MOST_JOBS, (os.cpu_count() or 1) - 1))
    if a.layer == "ros" and jobs > 1:
        found = side_by_side(chosen, lambda n, s, d: run_ros_suite(n, s, env, d), jobs)
    else:
        found = (run_package(name, suite, markers, a, env, graphs) for name, suite in chosen)
    for row, again in found:
        retried += again
        if row[-1]:
            rows.append(row)
    code = 1 if any(r[-1].startswith("FAILED") for r in rows) else 0
    text = table(a.layer, rows, retried, graphs)
    print("\n" + text)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as f:
            f.write(text + "\n\n")
    return code


if __name__ == "__main__":
    sys.exit(main())
