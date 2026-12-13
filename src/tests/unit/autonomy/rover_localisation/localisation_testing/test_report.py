"""The report: what is averaged, what counts as a failure, and the files."""

import csv

import pytest
from localisation_results import errors, result
from localisation_testing.report import label, run_rows, summarise, write_report

pytestmark = pytest.mark.unit

INFO = {
    "algorithms": ["ekf", "ukf"], "worlds": ["empty_world"], "setups": ["wheels"], "quick": [],
    "repeats": 2, "gui": False, "planned": 3, "cancelled": False, "total_s": 200.0,
}  # fmt: skip
DIVERGED = {"finite": False, "messages": 50, "rms": 0.01, "first_nan_s": 3.0}


def results():
    return [
        result(repeat=1, ekf=errors(0.2), ukf=errors(0.4)),
        result(repeat=2, ekf=errors(0.4), ukf=DIVERGED),
        result("wheels_imu", ekf=errors(1.0), ukf=None),
    ]


def test_a_failed_algorithm_enters_no_mean():
    summary = {s["algorithm"]: s for s in summarise(run_rows(results()))}
    ukf = summary["ukf"]
    assert (ukf["runs"], ukf["ok"], ukf["failed"]) == (3, 1, 2)
    assert ukf["rms"] == pytest.approx(0.4)  # not helped by the 0.01 of the diverged run
    assert summary["ekf"]["rms"] == pytest.approx(1.6 / 3)


def test_the_common_mean_is_over_the_cases_everyone_got_through():
    summary = {s["algorithm"]: s for s in summarise(run_rows(results()))}
    assert summary["ekf"]["common_rms"] == pytest.approx(0.2)
    assert summary["ukf"]["common_rms"] == pytest.approx(0.4)


def test_repeats_of_a_case_have_a_mean_and_a_spread():
    rows = summarise(run_rows(results()), by_case=True)
    ekf = next(r for r in rows if r["algorithm"] == "ekf" and r["setup"] == "wheels")
    assert ekf["rms"] == pytest.approx(0.3) and ekf["rms_std"] == pytest.approx(0.1)


def test_the_status_of_every_run_is_told():
    failed = {"kind": "sim", "world": "bars", "setup": "wheels", "repeat": 1,
              "algorithms": ["ekf"], "error": "Gazebo died"}  # fmt: skip
    status = [r["status"] for r in run_rows(results() + [failed])]
    assert status == ["ok", "ok", "ok", "not a number", "ok", "no estimate", "run failed"]


def test_the_report_has_a_pdf_and_the_tables(tmp_path):
    failed = {"kind": "sim", "world": "bars", "setup": "wheels", "repeat": 1,
              "algorithms": ["ekf", "ukf"], "error": "Gazebo died"}  # fmt: skip
    paths = write_report(results() + [failed], INFO, tmp_path)
    assert paths["report.pdf"].read_bytes().startswith(b"%PDF")
    with open(paths["runs.csv"]) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 8 and rows[0]["rms"] == "0.2" and rows[3]["rms"] == ""
    with open(paths["summary.csv"]) as f:
        summary = list(csv.DictReader(f))
    assert {r["world"] for r in summary} == {"all", "empty_world", "bars"}


def test_a_session_cancelled_before_any_result_still_reports(tmp_path):
    info = {**INFO, "cancelled": True}
    assert write_report([], info, tmp_path)["report.pdf"].exists()


def test_the_filters_of_two_wheel_inputs_are_rows_of_their_own_with_their_own_labels():
    keys = ["ekf_individual_wheels", "ekf_wheel_odometry"]
    one = result()
    both = {**one, "algorithms": keys, "filters": {k: one["filters"]["ekf"] for k in keys}}
    rows = run_rows([both])
    assert [r["algorithm"] for r in rows] == keys
    assert label(keys[1]) == "EKF (robot_localization), wheel odometry"
