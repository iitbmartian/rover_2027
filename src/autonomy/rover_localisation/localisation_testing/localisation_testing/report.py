"""The report of a session: runs.csv, summary.csv and report.pdf. No ROS and no GUI here.

An algorithm that gave no estimate or a value that is not a number counts as failed and enters no
mean. Since that would flatter an algorithm that fails on the hard cases, the summary also gives the
mean over the cases that every selected algorithm got through ("common rms").
"""

import csv
import math
import time
from pathlib import Path

import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.figure import Figure

from localisation_testing.filters import ALGORITHMS
from localisation_testing.noise import FIELDS

OK = "ok"
METRICS = (
    "rms", "final", "max", "percent_of_path", "yaw_rms_deg", "yaw_final_deg", "speed_rms",
    "rate_hz", "cpu_percent", "cpu_ms_per_s", "memory_mb",
)  # fmt: skip
RUN_FIELDS = (
    "kind", "world", "setup", "repeat", "algorithm", "status", *METRICS, "first_nan_s",
    "messages", "wall_s", "drive_s", "real_time_factor", "path_length",
)  # fmt: skip
SUMMARY_FIELDS = ("world", "setup", "algorithm", "runs", "ok", "failed", "rms_std", "common_rms")
SUMMARY_FIELDS += METRICS


def status_of(errors):
    if errors is None:
        return "no estimate"
    return OK if errors.get("finite") else "not a number"


def setup_label(result):
    """The sensor setup, with the wheel input when it is not the usual one."""
    mode = result.get("wheel_input", "individual_wheels")
    suffix = "" if mode == "individual_wheels" else f" [{mode}]"
    return f"{result['setup']}{suffix}"


def run_rows(results):
    """One row per run and algorithm."""
    rows = []
    for result in results:
        for name in result["algorithms"]:
            errors = result.get("filters", {}).get(name)
            row = {k: result.get(k) for k in ("kind", "world", "setup", "repeat")}
            row["setup"] = setup_label(result)
            row |= {k: result.get(k) for k in ("wall_s", "drive_s", "real_time_factor")}
            row["path_length"] = result.get("path_length")
            row["algorithm"] = name
            row["status"] = "run failed" if "error" in result else status_of(errors)
            if errors:
                keys = (*METRICS, "first_nan_s", "messages")
                row |= {k: errors.get(k) for k in keys}
                if row["status"] != OK:  # what could still be computed from it means nothing
                    row |= dict.fromkeys(METRICS)
            rows.append(row)
    return rows


def case_key(row):
    return row["world"], row["setup"], row["repeat"]


def mean(values):
    values = [v for v in values if v is not None and math.isfinite(v)]
    return float(np.mean(values)) if values else None


def summarise(rows, by_case=False):
    """The means per algorithm, or per world, setup and algorithm with by_case."""
    algorithms = {r["algorithm"] for r in rows}
    good = {}
    for row in rows:
        if row["status"] == OK:
            good.setdefault(case_key(row), set()).add(row["algorithm"])
    common = {key for key, names in good.items() if names == algorithms}
    groups = {}
    for row in rows:
        place = (row["world"], row["setup"]) if by_case else ("all", "all")
        groups.setdefault((*place, row["algorithm"]), []).append(row)
    out = []
    for (world, setup, name), members in groups.items():
        passed = [r for r in members if r["status"] == OK]
        line = {"world": world, "setup": setup, "algorithm": name, "runs": len(members)}
        line |= {"ok": len(passed), "failed": len(members) - len(passed)}
        line |= {k: mean(r.get(k) for r in passed) for k in METRICS}
        line["rms_std"] = float(np.std([r["rms"] for r in passed])) if len(passed) > 1 else None
        line["common_rms"] = mean(r["rms"] for r in passed if case_key(r) in common)
        out.append(line)
    return out


def write_csv(path, fields, rows):
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def text(value, decimals=3):
    if value is None:
        return "-"
    return f"{value:.{decimals}f}" if isinstance(value, float) else str(value)


def label(name):
    return ALGORITHMS[name].label if name in ALGORITHMS else name


def duration(seconds):
    return f"{int(seconds // 60)} min {int(seconds % 60)} s"


PAGE = (11.69, 8.27)  # A4 landscape, inches


def page(title):
    figure = Figure(figsize=PAGE)
    figure.suptitle(title, fontsize=14, x=0.05, ha="left")
    return figure


def draw_table(axes, head, body, size=8):
    axes.axis("off")
    if not body:
        return
    table = axes.table(cellText=body, colLabels=head, loc="upper center", cellLoc="right")
    table.auto_set_font_size(False)
    table.set_fontsize(size)
    table.auto_set_column_width(list(range(len(head))))
    table.scale(1.0, 1.4)
    for (row, _), cell in table.get_celld().items():
        if row == 0:
            cell.set_text_props(weight="bold")


def overview_page(pdf, rows, info, results):
    figure = page("Localisation test report")
    lines = [
        time.strftime("written %Y-%m-%d %H:%M"),
        f"runs: {len(results)} of {info['planned']} planned, total time {duration(info['total_s'])}"
        + (", CANCELLED" if info["cancelled"] else ""),
        f"worlds: {', '.join(info['worlds']) or '-'}",
        f"sensor setups: {', '.join(info['setups']) or '-'}    "
        f"wheel input: {', '.join(info.get('wheel_inputs', ['individual_wheels']))}",
        f"quick tests: {', '.join(info['quick']) or '-'}    repeats: {info['repeats']}    "
        f"Gazebo: {'with window' if info['gui'] else 'headless'}",
    ]
    figure.text(0.05, 0.90, "\n".join(lines), va="top", fontsize=10)
    head = ["algorithm", "ok / runs", "rms m", "common rms m", "final m", "max m", "yaw deg",
            "speed m/s", "cpu %", "MB", "Hz"]  # fmt: skip
    body = [
        [label(s["algorithm"]), f"{s['ok']} / {s['runs']}", text(s["rms"]), text(s["common_rms"]),
         text(s["final"]), text(s["max"]), text(s["yaw_rms_deg"], 1), text(s["speed_rms"]),
         text(s["cpu_percent"], 1), text(s["memory_mb"], 0), text(s["rate_hz"], 1)]
        for s in sorted(summarise(rows), key=lambda s: (s["failed"], s["rms"] or math.inf))
    ]  # fmt: skip
    draw_table(figure.add_axes((0.03, 0.28, 0.94, 0.45)), head, body)
    notes = (
        "Means over the runs an algorithm got through; failed runs are in 'ok / runs' only.\n"
        "'common rms' is the mean over the cases every algorithm got through.\n"
        "Errors are in the frame of the pose at the start of the drive. yaw: rms heading error.\n"
        "speed: rms error of the speed. cpu: of one core, MB: resident memory, Hz: estimates per\n"
        "second of the drive. Sorted by failures, then rms."
    )
    figure.text(0.05, 0.22, notes, va="top", fontsize=9)
    failed = [r for r in rows if r["status"] != OK]
    if failed:
        listed = [
            f"{r['world']} / {r['setup']} run {r['repeat']}: {label(r['algorithm'])}: {r['status']}"
            + (f" after {r['first_nan_s']:.1f} s" if r.get("first_nan_s") is not None else "")
            for r in failed[:6]
        ]
        if len(failed) > 6:
            listed.append(f"... and {len(failed) - 6} more, see runs.csv")
        figure.text(0.05, 0.13, "Failures\n" + "\n".join(listed), va="top", fontsize=8)
    pdf.savefig(figure)


def case_table_pages(pdf, rows, key, title, decimals=3, per_page=18):
    """A matrix of one metric: cases down, algorithms across, mean and spread over the repeats."""
    summary = summarise(rows, by_case=True)
    names = list(dict.fromkeys(r["algorithm"] for r in rows))
    cells = {(s["world"], s["setup"], s["algorithm"]): s for s in summary}
    cases = list(dict.fromkeys((r["world"], r["setup"]) for r in rows))
    for first in range(0, len(cases), per_page):
        body = []
        for world, setup in cases[first : first + per_page]:
            line = [f"{world} / {setup}"]
            for name in names:
                s = cells.get((world, setup, name))
                if s is None or s[key] is None:
                    line.append("FAILED" if s else "-")
                    continue
                value = text(s[key], decimals)
                if key == "rms" and s["rms_std"] is not None:
                    value += f" ±{s['rms_std']:.{decimals}f}"
                if s["failed"]:
                    value += f" ({s['failed']} failed)"
                line.append(value)
            body.append(line)
        figure = page(title)
        draw_table(figure.add_axes((0.02, 0.05, 0.96, 0.84)), ["world / setup", *names], body)
        pdf.savefig(figure)


MEASURED = (("gps_horizontal_m", 4), ("gps_vertical_m", 4), ("imu_gyro_rad_s", 5))


def settings_page(pdf, info, results):
    """The sensor noise the session ran with, and what each run confirmed of it."""
    figure = page("Settings used")
    changed = set(info.get("noise_changed", ()))
    body = [
        [
            FIELDS[name].label,
            f"{value:g}",
            "set for this session" if name in changed else "base file",
        ]
        for name, value in info.get("noise", {}).items()
    ]
    draw_table(figure.add_axes((0.03, 0.55, 0.94, 0.34)), ["sensor noise", "value", "from"], body)
    head = ["run", "parameters read from the nodes", "GPS horizontal m", "GPS vertical m",
            "gyro rad/s"]  # fmt: skip
    body = []
    for result in results[:18]:
        measured = result.get("noise_measured") or {}
        checked = result.get("parameters_checked")
        body.append(
            [
                f"{result['world']} / {setup_label(result)} {result.get('repeat', 1)}",
                f"{checked} as chosen" if checked else "not checked",
                *(text(measured.get(key), digits) for key, digits in MEASURED),
            ]
        )
    draw_table(figure.add_axes((0.03, 0.04, 0.94, 0.44)), head, body, 7)
    more = f" (first 18 of {len(results)} runs, see the runs folder)" if len(results) > 18 else ""
    figure.text(0.05, 0.50, f"Noise measured while standing still{more}", fontsize=9)
    pdf.savefig(figure)


def run_page(pdf, result):
    title = f"{result['world']} / {setup_label(result)}, run {result.get('repeat', 1)}"
    figure = page(title)
    if "error" in result:
        figure.text(0.05, 0.85, "The run failed:\n\n" + result["error"][-2500:], va="top",
                    fontsize=7, family="monospace", wrap=True)  # fmt: skip
        pdf.savefig(figure)
        return
    paths = result.get("paths", {})
    truth = np.array(paths.get("truth") or np.empty((0, 4)))
    left = figure.add_axes((0.06, 0.40, 0.40, 0.48))
    right = figure.add_axes((0.55, 0.40, 0.42, 0.48))
    if len(truth):
        left.plot(truth[:, 1], truth[:, 2], color="black", linewidth=2, label="truth")
    for index, name in enumerate(result["algorithms"]):
        path = np.array(paths.get(name) or np.empty((0, 4)))
        if len(path) < 2 or len(truth) < 2:
            continue
        color = f"C{index}"
        left.plot(path[:, 1], path[:, 2], color=color, linewidth=1, label=label(name))
        x = np.interp(path[:, 0], truth[:, 0], truth[:, 1])
        y = np.interp(path[:, 0], truth[:, 0], truth[:, 2])
        right.plot(path[:, 0], np.hypot(path[:, 1] - x, path[:, 2] - y), color=color, linewidth=1)
    left.set_title("path, from the start pose", fontsize=10)
    left.set_xlabel("x m")
    left.set_ylabel("y m")
    left.set_aspect("equal", adjustable="datalim")
    right.set_title("position error", fontsize=10)
    right.set_xlabel("s since the start of the drive")
    right.set_ylabel("m")
    for axes in (left, right):
        axes.grid(True, alpha=0.3)
    if left.get_legend_handles_labels()[0]:
        left.legend(fontsize=7, loc="best")
    head = [
        "algorithm",
        "status",
        "rms m",
        "final m",
        "max m",
        "yaw deg",
        "speed m/s",
        "cpu %",
        "Hz",
    ]
    body = [
        [label(r["algorithm"]), r["status"], text(r.get("rms")), text(r.get("final")),
         text(r.get("max")), text(r.get("yaw_rms_deg"), 1), text(r.get("speed_rms")),
         text(r.get("cpu_percent"), 1), text(r.get("rate_hz"), 1)]
        for r in run_rows([result])
    ]  # fmt: skip
    draw_table(figure.add_axes((0.03, 0.02, 0.94, 0.28)), head, body)
    facts = (
        f"{result['path_length']:.1f} m driven in {result['drive_s']:.0f} s, run took "
        f"{result.get('wall_s', 0):.0f} s"
    )
    if result.get("real_time_factor"):
        facts += f", real time factor {result['real_time_factor']:.2f}"
    if result.get("gps"):
        gps = result["gps"]
        facts += f", odometry/gps rms {gps['rms']:.2f} m (origin off {gps['origin_offset']:.2f} m)"
    figure.text(0.05, 0.915, facts, fontsize=9)
    pdf.savefig(figure)


def write_report(results, info, out):
    """Write runs.csv, summary.csv and report.pdf into `out`, return their paths."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    rows = run_rows(results)
    paths = {name: out / name for name in ("report.pdf", "runs.csv", "summary.csv")}
    write_csv(paths["runs.csv"], RUN_FIELDS, rows)
    write_csv(paths["summary.csv"], SUMMARY_FIELDS, summarise(rows) + summarise(rows, by_case=True))
    with PdfPages(paths["report.pdf"]) as pdf:
        overview_page(pdf, rows, info, results)
        settings_page(pdf, info, results)
        if rows:
            case_table_pages(
                pdf, rows, "rms", "Position error, rms in m (mean ± spread of repeats)"
            )
            case_table_pages(pdf, rows, "final", "Final position error in m")
            case_table_pages(pdf, rows, "yaw_rms_deg", "Heading error, rms in degrees", 1)
            case_table_pages(pdf, rows, "cpu_percent", "Processor use, % of one core", 1)
        for result in results:
            run_page(pdf, result)
    return paths
