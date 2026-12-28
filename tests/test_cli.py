"""The griplab CLI: exit codes, head line, bundle, input errors and environment (smoke, audit, model path)."""
import csv
import functools
import json
import os
import re
import subprocess
import sys
import types
from pathlib import Path

import pytest

from fixtures.helpers import (
    BoomFinger, ComputedFinger, SkewedJacobianFinger, refuse_comparison, set_dotted,
)
from fixtures.planar import FLIP_GRID, make_endpoints_coincident, raw_analytic, sweep_raw
from griplab import cli
from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.states import Check, GripLabError, Outcome, Reason, Source
from griplab.osim import environment
from griplab.pipeline import run_pipeline

REPO = Path(__file__).resolve().parent.parent
FIXTURE = REPO / "tests" / "fixtures" / "analytic_case.json"
FIRST_CASE = REPO / "cases" / "first_case_load_only.json"
ZERO = {"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 0}
GOOD_SHA = "ab" * 32
ORIGINAL_MODEL_SHA = "66488a7819cecac562bda9c59b935c1e4c7b78c7bdb21d2ef44e23f6198c1996"


@pytest.fixture(scope="module", autouse=True)
def _cache_git_identity():
    """One ``git`` call per argument list in this module, not two subprocesses per run. No test
    here changes the repository or patches ``_git``."""
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(environment, "_git", functools.cache(environment._git))
        yield


def write_case(tmp_path: Path, poses=None, name="case.json", **overrides) -> Path:
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    if poses is not None:
        raw["poses"] = [
            {"id": f"p{i}", "unit": "deg", "time_s": None, "values": v} for i, v in enumerate(poses)
        ]
    set_dotted(raw, overrides)
    p = tmp_path / name
    p.write_text(json.dumps(raw), encoding="utf-8")
    return p


def run_analytic(case: Path, out: Path) -> int:
    return cli.main(["run", str(case), "--out", str(out), "--backend", "analytic"])


def bundles(out: Path) -> list[Path]:
    return [p for p in out.iterdir() if not p.name.startswith(".")] if out.exists() else []


def only_bundle(out: Path) -> Path:
    (d,) = bundles(out)
    return d


def report_of(out: Path) -> dict:
    return json.loads((only_bundle(out) / "report.json").read_text(encoding="utf-8"))


TWO_TARGETS = {
    "scope.target_coordinates": ["MCP2_flex", "PIP_flex"],
    "scope.human_contribution_Nm": {"MCP2_flex": 0.0, "PIP_flex": 0.0},
}
# A candidate error found at the pose, not in the case file: both endpoints at the PIP joint
# (L = 0, so the direction is undefined: COINCIDENT_ENDPOINTS). It is a per-candidate error, so
# the run goes on.
COINCIDENT = {"candidates": make_endpoints_coincident(raw_analytic())["candidates"]}
TWO_POSES = [dict(ZERO), {"MCP2_flex": 0, "PIP_flex": 0}]  # the 2nd is missing DIP


PIP_SYNTHETIC = REPO / "cases" / "first_case_pip_synthetic.json"


def _computed_mount_run(hardware_source="synthetic_test_only"):
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    raw["candidates"][0]["source"] = "computed"
    raw["hardware"]["source"] = hardware_source
    return run_pipeline(parse_case(raw), ComputedFinger())


def _inject_reference_check(monkeypatch, check):
    real = cli.run_pipeline

    def patched(case, backend, reference=None):
        run = real(case, backend, reference)
        for pose in run.poses:
            if pose.error is None:
                pose.reference_check = check
        run.reference_uncompared = None  # a real run with a check never has this set
        return run

    monkeypatch.setattr(cli, "run_pipeline", patched)


def _mismatch_check():
    return Check("reference_regression", Outcome.FAIL, 0.0123, 1e-9, "N·m", Reason.REFERENCE_MISMATCH, "x")


def _summary_run(source, with_candidates=False):
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    if not with_candidates:
        raw["candidates"] = []
    run = run_pipeline(parse_case(raw), PlanarFinger())
    run.source = Source(source)
    return run


@pytest.fixture
def fake_reference_dir(tmp_path, monkeypatch):
    from griplab import reference

    ref = tmp_path / "repo" / "reference"
    (ref / "first-case").mkdir(parents=True)
    monkeypatch.setattr(reference, "DEFAULT_REFERENCE_PATH", ref / "first-case" / "first_case_results.json")
    return ref


# A pose range that varies a coordinate the backend does not know ("bogus", present only in the base
# pose). The coordinate names are checked before any pose runs, so the run stops at the base pose.
UNKNOWN_VARIED = {
    "poses": [
        {"id": "ref", "unit": "deg", "time_s": None, "values": {**ZERO, "bogus": 0}},
        {"id": "p2", "unit": "deg", "time_s": None, "values": {"MCP2_flex": 0, "PIP_flex": 10, "DIP_flex": 0}},
    ],
    "pose_range": {
        "base": "ref", "mode": "independent_grid",
        "vary": {"bogus": {"start": 0, "stop": 10, "step": 10, "unit": "deg"}},
    },
}


# ------------------------------------------------------------------ exit codes


def test_cli_partial_run_exit_5(tmp_path, capsys):
    case = write_case(tmp_path, TWO_POSES)
    out = tmp_path / "out"
    assert run_analytic(case, out) == 5
    d = only_bundle(out)
    done = json.loads((d / "COMPLETE.json").read_text())
    assert done["partial"] is True and done["n_failed_poses"] == 1
    first = capsys.readouterr().out.splitlines()[0]
    assert first == "PARTIAL: 1 of 2 poses failed"
    assert report_of(out)["partial"] is True


def test_cli_all_poses_failed_exit_1(tmp_path):
    bad = {"MCP2_flex": 0, "PIP_flex": 0}
    case = write_case(tmp_path, [bad, dict(bad)])
    out = tmp_path / "out"
    assert run_analytic(case, out) == 1
    d = only_bundle(out)
    assert not (d / "COMPLETE.json").exists()
    rep = json.loads((d / "report.json").read_text())
    assert rep["execution"] == "failed" and rep["n_failed_poses"] == 2


def test_cli_hash_mismatch_exit_3(tmp_path, capsys):
    dummy = tmp_path / "dummy.osim"
    dummy.write_text("<not really a model/>")
    case = write_case(tmp_path, **{"model.sha256": GOOD_SHA})
    out = tmp_path / "out"
    code = cli.main(["run", str(case), "--out", str(out), "--model", str(dummy)])
    assert code == 3
    assert "error: model_hash_mismatch:" in capsys.readouterr().err
    assert bundles(out) == []


def test_cli_version_mismatch_exit_4(tmp_path, monkeypatch, capsys):
    fake = types.ModuleType("opensim")
    fake.GetVersion = lambda: "4.5-fake"
    monkeypatch.setitem(sys.modules, "opensim", fake)
    dummy = tmp_path / "dummy.osim"
    dummy.write_text("<not really a model/>")
    out = tmp_path / "out"
    code = cli.main(["run", str(write_case(tmp_path)), "--out", str(out), "--model", str(dummy)])
    assert code == 4
    assert "error: opensim_version_mismatch:" in capsys.readouterr().err
    assert bundles(out) == []


@pytest.mark.opensim
def test_allow_hash_mismatch_records_status(tmp_path, model_path):
    case = write_case(
        tmp_path,
        poses=[{
            "elbow_flexion": 0, "pro_sup": 0, "MCP2_lateral": 0, "MCP2_flex": 30, "PIP_flex": 45,
            "DIP_flex": 20, "thumb_abd": 0, "thumb_flex": 0, "deviation": 0, "flexion": 0,
        }],
        **{"model.sha256": GOOD_SHA, "model.allow_hash_mismatch": True,
           "scope.demand_coordinates": ["MCP2_flex", "PIP_flex", "DIP_flex"], "candidates": []},
    )
    out = tmp_path / "out"
    assert cli.main(["run", str(case), "--out", str(out), "--model", str(model_path)]) == 0
    rep = report_of(out)
    assert rep["model"]["hash_status"] == "mismatch"
    assert any(w.startswith("model_hash_mismatch") for w in rep["model"]["warnings"])


def test_infeasible_candidate_still_exits_0_and_says_why(tmp_path, capsys):
    path = write_case(tmp_path)
    raw = json.loads(path.read_text(encoding="utf-8"))
    raw["hardware"]["max_pull"] = 1
    path.write_text(json.dumps(raw), encoding="utf-8")
    assert run_analytic(path, tmp_path / "out") == 0
    lines = capsys.readouterr().out.splitlines()
    assert (
        "ref planar-1 PIP_flex: -3.5 N (pull) — infeasible [force_limit_exceeded]"
        " — synthetic mount, synthetic hardware" in lines
    )


def test_infeasible_on_an_untrusted_transmission_names_the_cross_check_on_line_and_csv(
    tmp_path, monkeypatch, capsys
):
    monkeypatch.setattr(cli, "PlanarFinger", SkewedJacobianFinger)
    path = write_case(tmp_path, **{"hardware.max_push": 1, "hardware.max_pull": 1})
    out = tmp_path / "out"
    assert run_analytic(path, out) == 0
    lines = [ln for ln in capsys.readouterr().out.splitlines() if ln.startswith("ref planar-1 ")]
    assert len(lines) == 1
    assert "infeasible [force_limit_exceeded, step_check_failed]" in lines[0]
    with open(only_bundle(out) / "per_pose.csv", newline="", encoding="utf-8") as f:
        by = {r["output"]: r for r in csv.DictReader(f) if r["candidate_id"]}
    row = by["required_force:PIP_flex"]
    assert row["status"] == "infeasible"
    assert row["reason"] == "force_limit_exceeded, step_check_failed"


def test_unexpected_pipeline_error_exit_1_with_bundle(tmp_path, monkeypatch):
    class Broken(PlanarFinger):
        def set_pose(self, values_rad, *, check_range=True):
            raise RuntimeError("kaboom")

    monkeypatch.setattr(cli, "PlanarFinger", Broken)
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path), out) == 1
    rep = report_of(out)
    assert rep["execution"] == "failed" and any("kaboom" in line for line in rep["logs"])
    assert not (only_bundle(out) / "COMPLETE.json").exists()


def test_cancel_exit_1_and_logged(tmp_path, monkeypatch):
    class Cancelling(PlanarFinger):
        def set_pose(self, values_rad, *, check_range=True):
            raise KeyboardInterrupt

    monkeypatch.setattr(cli, "PlanarFinger", Cancelling)
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path), out) == 1
    rep = report_of(out)
    assert rep["execution"] == "failed" and "cancelled" in rep["logs"]


@pytest.mark.parametrize(
    "reason, code",
    [
        (Reason.MODEL_HASH_MISMATCH, 3),
        (Reason.OPENSIM_VERSION_MISMATCH, 4),
        (Reason.INVALID_INPUT, 2), (Reason.MISSING_FIELD, 2), (Reason.NON_FINITE, 2),
        (Reason.UNIT_UNKNOWN, 2), (Reason.FRAME_UNSUPPORTED, 2), (Reason.MODEL_NOT_FOUND, 2),
        (Reason.MODEL_PARSE_ERROR, 2), (Reason.BODY_NOT_FOUND, 2),
        (Reason.COORDINATE_NOT_FOUND, 2), (Reason.DEPENDENT_COORDINATE, 2),
        (Reason.OUTPUT_EXISTS, 2), (Reason.UNSUPPORTED_SCOPE, 2),
        (Reason.ASSEMBLY_MISMATCH, 1), (Reason.STEP_CHECK_FAILED, 1), (Reason.CANCELLED, 1),
    ],
)
def test_exit_code_for_reason(reason, code):
    assert cli.exit_code_for(reason) == code


def test_error_line_includes_field(capsys):
    cli._print_error(GripLabError(Reason.INVALID_INPUT, "bad thing", "load.body"))
    assert capsys.readouterr().err == "error: invalid_input: bad thing (field: load.body)\n"


def test_error_line_without_field(capsys):
    cli._print_error(GripLabError(Reason.INVALID_INPUT, "bad thing"))
    assert capsys.readouterr().err == "error: invalid_input: bad thing\n"


def test_partial_run_with_a_reference_mismatch_exits_6_and_prints_both_head_lines(
    tmp_path, monkeypatch, capsys
):
    _inject_reference_check(monkeypatch, _mismatch_check())
    case = write_case(tmp_path, TWO_POSES, **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    out = tmp_path / "out"
    assert run_analytic(case, out) == 6  # wrong numbers outrank missing poses
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].startswith("REFERENCE MISMATCH: 1 pose(s) differ")
    assert lines[1] == "PARTIAL: 1 of 2 poses failed"
    done = json.loads((only_bundle(out) / "COMPLETE.json").read_text())
    assert done["partial"] is True


def test_failed_run_with_a_reference_mismatch_still_exits_1(tmp_path, monkeypatch):
    monkeypatch.setattr(cli, "PlanarFinger", lambda: BoomFinger(RuntimeError("kaboom"), 2))
    _inject_reference_check(monkeypatch, _mismatch_check())
    case = write_case(tmp_path, [dict(ZERO), dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    assert run_analytic(case, tmp_path / "out") == 1


def test_reference_mismatch_outranks_post_processing_errors_but_the_line_is_printed(
    tmp_path, monkeypatch, capsys
):
    _inject_reference_check(monkeypatch, _mismatch_check())
    refuse_comparison(monkeypatch)
    case = write_case(tmp_path, **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    assert run_analytic(case, tmp_path / "out") == 6
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].startswith("REFERENCE MISMATCH:")
    assert lines[1].startswith("COMPLETED WITH REFERENCE MISMATCH:")
    assert "POST-PROCESSING ERRORS: comparison not made: boom" in lines


def test_candidate_errors_outrank_post_processing_errors_but_the_line_is_printed(
    tmp_path, monkeypatch, capsys
):
    refuse_comparison(monkeypatch)
    path = write_case(
        tmp_path, **COINCIDENT,
    )
    out = tmp_path / "out"
    # the head shows candidate errors first, but the exit code reports the post-processing failure
    assert run_analytic(path, out) == 7
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].startswith("COMPLETED WITH CANDIDATE ERRORS:")
    assert lines[1] == "POST-PROCESSING ERRORS: comparison not made: boom"
    assert report_of(out)["post_processing"]["comparison"] == {"status": "failed", "reason": "boom"}


# ------------------------------------------------------------------ head line


def test_summary_is_answer_first_with_values_units_status_and_path(tmp_path, capsys):
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path), out) == 0
    lines = capsys.readouterr().out.splitlines()
    assert "PARTIAL" not in lines[0]
    text = "\n".join(lines)
    assert "holding_torque:PIP_flex" in text and "N·m" in text and "[ok]" in text
    assert "0.035" in text
    assert lines[-1].endswith(str(only_bundle(out)))
    assert (
        "ref planar-1 PIP_flex: -3.5 N (pull) — feasible — synthetic mount, synthetic hardware"
        in lines
    )


def test_unknown_load_candidate_summary_line_names_the_cause(tmp_path, capsys):
    assert run_analytic(write_case(tmp_path, load=None), tmp_path / "out") == 0
    lines = capsys.readouterr().out.splitlines()
    assert (
        "ref planar-1 PIP_flex: unknown (load_unknown) — unassessed [load_unknown]"
        " — synthetic mount, synthetic hardware" in lines
    )


def test_candidate_error_is_in_the_summary_and_bundle_with_exit_0(tmp_path, capsys):
    path = write_case(
        tmp_path, **COINCIDENT,
    )
    out = tmp_path / "out"
    assert run_analytic(path, out) == 0
    text = capsys.readouterr().out
    assert "ref planar-1: failed (coincident_endpoints):" in text
    (cand,) = report_of(out)["poses"][0]["candidates"]
    assert cand["error"] == "coincident_endpoints" and cand["solution"] is None
    # the head line must not read as a clean OK: the failed candidate is counted and named
    assert not text.splitlines()[0].startswith("OK:")
    assert text.splitlines()[0] == (
        "COMPLETED WITH CANDIDATE ERRORS: 1 pose(s) run, 1 output(s) unknown,"
        " 1 candidate(s) failed [synthetic_fixture]"
    )
    (row,) = [r for r in csv.DictReader(
        (only_bundle(out) / "per_pose.csv").open(encoding="utf-8")) if r["candidate_id"]]
    assert row["status"] == "failed" and row["value"] == "" and row["reason"] == "coincident_endpoints"


def test_failed_candidate_is_named_in_a_partial_head_line_too(tmp_path, capsys):
    path = write_case(
        tmp_path, TWO_POSES, **COINCIDENT,
    )
    assert run_analytic(path, tmp_path / "out") == 5
    assert capsys.readouterr().out.splitlines()[0] == (
        "PARTIAL: 1 of 2 poses failed, 1 candidate(s) failed"
    )


def test_computed_mount_with_synthetic_hardware_is_not_headed_computed():
    run = _computed_mount_run()
    assert run.source.value == "computed"
    assert run.poses[0].candidates[0].geometry.source.value == "computed"
    rows = cli.per_pose_rows(run, "h")
    head = cli._summary_lines(run, rows)[0]
    assert head == "OK: 1 pose(s) run [hardware synthetic_test_only]"
    assert "computed" not in head
    by = {r["output"]: r for r in rows if r["candidate_id"]}
    # the feasibility row takes the weaker of mount and hardware; geometry rows keep the mount's
    assert by["required_force:PIP_flex"]["source"] == "synthetic_fixture"
    assert by["actuator_length"]["source"] == "computed"


def test_computed_mount_with_non_synthetic_hardware_may_say_computed():
    run = _computed_mount_run(hardware_source="manufacturer datasheet")
    rows = cli.per_pose_rows(run, "h")
    assert cli._summary_lines(run, rows)[0] == "OK: 1 pose(s) computed"
    assert {r["source"] for r in rows if r["candidate_id"]} == {"computed"}


def test_failed_pose_summary_line_names_the_problem(tmp_path, capsys):
    assert run_analytic(write_case(tmp_path, TWO_POSES), tmp_path / "out") == 5
    lines = capsys.readouterr().out.splitlines()
    (line,) = [x for x in lines if x.startswith("p1  pose:")]
    assert "failed (missing_field)" in line and "DIP_flex" in line and line.endswith("[failed]")


def test_failed_reference_check_is_the_first_summary_line_and_a_csv_row(tmp_path, monkeypatch, capsys):

    chk = Check("reference_regression", Outcome.FAIL, 0.0123, 1e-9, "N·m", Reason.REFERENCE_MISMATCH, "x")
    _inject_reference_check(monkeypatch, chk)
    case = write_case(tmp_path, **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    out = tmp_path / "out"
    code = run_analytic(case, out)
    lines = capsys.readouterr().out.splitlines()
    assert lines[0] == (
        "REFERENCE MISMATCH: 1 pose(s) differ from the preserved reference (tolerance 1e-09 N·m)"
    )
    assert any(x.startswith("ref  reference_regression: 0.0123 N·m [fail]") for x in lines)
    assert not any(x.startswith("OK:") for x in lines)
    assert lines[1] == "COMPLETED WITH REFERENCE MISMATCH: 1 pose(s) run [synthetic_fixture]"
    assert code == 6  # completed, reference mismatch
    assert (only_bundle(out) / "COMPLETE.json").exists()
    csv_text = (only_bundle(out) / "per_pose.csv").read_text(encoding="utf-8")
    assert "reference_regression" in csv_text


def test_passing_reference_check_prints_a_row_and_no_mismatch_line(tmp_path, monkeypatch, capsys):
    _inject_reference_check(monkeypatch, Check("reference_regression", Outcome.PASS, 0.0, 1e-9, "N·m"))
    case = write_case(tmp_path, **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    assert run_analytic(case, tmp_path / "out") == 0
    lines = capsys.readouterr().out.splitlines()
    assert not any("REFERENCE MISMATCH" in x for x in lines)
    assert any(x.startswith("ref  reference_regression: 0 N·m [pass]") for x in lines)


def test_run_without_a_load_does_not_say_computed(tmp_path, capsys):
    assert run_analytic(write_case(tmp_path, load=None), tmp_path / "out") == 0
    first = capsys.readouterr().out.splitlines()[0]
    # no load: the candidate's force is unknown, so it is unassessed and nothing is feasible;
    # 4 load outputs plus the candidate's required force and residual torque are unknown
    assert first == "COMPLETED, NO FEASIBLE CANDIDATE: 1 pose(s) run, 0 infeasible, 1 unassessed, 6 output(s) unknown [synthetic_fixture]"
    assert "computed" not in first


def test_analytic_run_with_everything_known_is_labelled_not_computed(tmp_path, capsys):
    assert run_analytic(write_case(tmp_path), tmp_path / "out") == 0
    first = capsys.readouterr().out.splitlines()[0]
    assert first == "OK: 1 pose(s) run [synthetic_fixture]"
    assert "computed" not in first


def test_computed_source_with_everything_known_says_computed():
    run = _summary_run("computed")
    assert cli._summary_lines(run, cli.per_pose_rows(run, "h"))[0] == "OK: 1 pose(s) computed"


def test_computed_source_with_unknowns_has_no_source_suffix():
    run = _summary_run("computed")
    rows = [dict(r, value=None, status="unassessed") for r in cli.per_pose_rows(run, "h")]
    head = cli._summary_lines(run, rows)[0]
    assert head == f"OK: 1 pose(s) run, {len(rows)} output(s) unknown"


def test_computed_run_with_a_synthetic_mount_never_says_computed():
    run = _summary_run("computed", with_candidates=True)
    head = cli._summary_lines(run, cli.per_pose_rows(run, "h"))[0]
    assert head == "OK: 1 pose(s) run [mount synthetic_fixture, hardware synthetic_test_only]"
    assert "computed" not in head


def test_reference_source_is_labelled_not_computed():
    run = _summary_run("reference")
    head = cli._summary_lines(run, cli.per_pose_rows(run, "h"))[0]
    assert head == "OK: 1 pose(s) run [reference]"


def test_failed_head_line_counts_every_pose_in_the_case_and_logs_the_unrun(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "PlanarFinger", lambda: BoomFinger(RuntimeError("kaboom"), 2))
    case = write_case(tmp_path, [dict(ZERO), dict(ZERO), dict(ZERO)])
    out = tmp_path / "out"
    assert run_analytic(case, out) == 1
    lines = capsys.readouterr().out.splitlines()
    assert lines[0] == "FAILED: run did not complete (0 of 3 poses failed)"
    assert "note: poses not run: p1, p2" in lines
    assert "poses not run: p1, p2" in report_of(out)["logs"]


@pytest.mark.opensim
def test_real_reference_regression_is_visible_in_the_cli(tmp_path, model_path, monkeypatch, capsys):
    import dataclasses

    from griplab import pipeline
    from griplab.reference import load_reference

    real = load_reference()
    monkeypatch.setattr(
        pipeline, "load_reference",
        lambda *a, **k: dataclasses.replace(real, holding_Nm=(0.07, 0.05, 0.02)),
    )
    code = cli.main(["run", "cases/first_case_load_only.json", "--out", str(tmp_path / "o"),
                     "--model", str(model_path)])
    lines = capsys.readouterr().out.splitlines()
    assert code == 6
    assert (next((tmp_path / "o").iterdir()) / "COMPLETE.json").exists()
    assert lines[0].startswith("REFERENCE MISMATCH: 1 pose(s) differ")
    assert lines[1].startswith("COMPLETED WITH REFERENCE MISMATCH: 1 pose(s) computed")
    assert not any(x.startswith("OK:") for x in lines)
    assert any("reference_regression" in x and "[fail]" in x for x in lines)


def test_declared_reference_on_the_analytic_backend_says_why_it_was_not_compared(tmp_path, capsys):
    case = write_case(tmp_path, **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    out = tmp_path / "out"
    assert run_analytic(case, out) == 0
    reason = "reference declared but not compared: backend source is synthetic_fixture, not computed"
    assert reason in report_of(out)["logs"]
    assert f"note: {reason}" in capsys.readouterr().out.splitlines()


def test_declared_reference_not_compared_is_on_the_head_line(tmp_path, capsys):
    case = write_case(tmp_path, **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    assert run_analytic(case, tmp_path / "out") == 0
    head = capsys.readouterr().out.splitlines()[0]
    assert head.startswith("OK:") and "reference declared but not compared" in head


@pytest.mark.opensim
def test_declared_reference_not_compared_on_the_real_model_is_on_the_head_line(
    tmp_path, model_path, capsys
):
    # Computed backend, reference declared, but the pose is not the reference pose (PIP_flex 46,
    # not 45 deg): no pose gets a reference check, so the head flags it. Exit code stays 0.
    raw = json.loads((REPO / "cases" / "first_case_load_only.json").read_text(encoding="utf-8"))
    assert raw["model"]["reference_sha256"] and raw["poses"][0]["values"]["PIP_flex"] == 45
    raw["poses"][0]["values"]["PIP_flex"] = 46
    case = tmp_path / "case.json"
    case.write_text(json.dumps(raw), encoding="utf-8")
    assert cli.main(["run", str(case), "--out", str(tmp_path / "o"), "--model", str(model_path)]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out[0] == "OK: 1 pose(s) computed (reference declared but not compared)"
    assert "note: reference declared but not compared: no pose matches the reference case exactly" in out
    rep = report_of(tmp_path / "o")
    assert rep["reference_comparison"] is None
    assert rep["reference_uncompared"] == "no pose matches the reference case exactly"


def test_no_reference_note_on_the_head_line_when_none_is_declared(tmp_path, capsys):
    case = write_case(tmp_path)
    assert run_analytic(case, tmp_path / "out") == 0
    assert "reference declared" not in capsys.readouterr().out.splitlines()[0]


def test_reference_mismatch_head_outranks_candidate_errors(tmp_path, monkeypatch, capsys):
    _inject_reference_check(monkeypatch, _mismatch_check())
    path = write_case(
        tmp_path,
        **{"model.reference_sha256": ORIGINAL_MODEL_SHA}, **COINCIDENT,
    )
    assert run_analytic(path, tmp_path / "out") == 6
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].startswith("REFERENCE MISMATCH:")
    assert lines[1].startswith("COMPLETED WITH REFERENCE MISMATCH:")
    assert "1 candidate(s) failed" in lines[1]


def _summary_line(tmp_path, capsys, raw):
    case = tmp_path / "c.json"
    case.write_text(json.dumps(raw))
    cli.main(["run", str(case), "--out", str(tmp_path / "out"), "--backend", "analytic"])
    return [ln for ln in capsys.readouterr().out.splitlines() if ln.startswith("summary ")]


def test_summary_says_unknown_not_no_push_when_no_force_was_solved(tmp_path, capsys):
    raw = sweep_raw(FLIP_GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    raw["load"] = None  # no load: the demand and so every force is unknown
    (line,) = _summary_line(tmp_path, capsys, raw)
    assert "max push unknown, max pull unknown" in line
    assert "no push" not in line and "no pull" not in line


def test_summary_keeps_no_push_no_pull_for_a_real_zero(tmp_path, capsys):
    raw = sweep_raw(FLIP_GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    raw["load"]["force"] = [0.0, 0.0, 0.0]  # a solved force of exactly 0 is "no push / no pull"
    (line,) = _summary_line(tmp_path, capsys, raw)
    assert "max push no push, max pull no pull" in line


def test_summary_says_failures_are_for_this_candidate(tmp_path, capsys):
    raw = sweep_raw(FLIP_GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    make_endpoints_coincident(raw)  # a candidate error at every pose
    (line,) = _summary_line(tmp_path, capsys, raw)
    assert "4 poses, 4 failed for this candidate;" in line
    assert "4 poses, 4 failed;" not in line


# ------------------------------------------------------------------ bundle


def test_cli_run_analytic_writes_complete_bundle(tmp_path):
    assert cli.main(["run", str(FIXTURE), "--out", str(tmp_path), "--backend", "analytic"]) == 0
    (d,) = [p for p in tmp_path.iterdir() if not p.name.startswith(".")]
    rep = json.loads((d / "report.json").read_text())
    assert rep["source"] == "synthetic_fixture" and (d / "COMPLETE.json").exists()
    assert rep["physical_validation"] == "unassessed" and rep["input_snapshot"]["case_id"]


@pytest.mark.opensim
def test_cli_first_case_load_only(tmp_path, model_path):
    assert cli.main(["run", "cases/first_case_load_only.json", "--out", str(tmp_path),
                     "--model", str(model_path)]) == 0
    rep = json.loads(next(tmp_path.glob("*/report.json")).read_text())
    assert rep["source"] == "computed" and rep["reference_comparison"]["check"]["outcome"] == "pass"
    assert rep["model"]["hash_status"] == "match"


@pytest.mark.opensim
def test_first_case_synthetic_mount_runs_with_honest_labels(tmp_path, model_path, capsys):
    assert cli.main(["run", "cases/first_case_pip_synthetic.json", "--out", str(tmp_path),
                     "--model", str(model_path)]) == 0
    rep = json.loads(next(tmp_path.glob("*/report.json")).read_text(encoding="utf-8"))
    cand = rep["poses"][0]["candidates"][0]
    assert cand["geometry"]["source"] == "synthetic_fixture" and rep["hardware_source"] == "synthetic_test_only"
    order = cand["geometry"]["coordinate_order"]
    R = cand["geometry"]["transmission_m_per_rad"][order.index("PIP_flex")]
    tau = rep["poses"][0]["demand"]["assistance_Nm"][0]
    assert cand["solution"]["force_N"] == pytest.approx(tau / R, rel=1e-12)
    assert cand["solution"]["direction"] == "push" and cand["feasibility"] == "feasible"
    assert cand["verdict"] == "feasible — synthetic mount, synthetic hardware"
    assert rep["source"] == "computed"  # the load demand is computed; the mount is not
    out = capsys.readouterr().out
    first = out.splitlines()[0]
    assert first == "OK: 1 pose(s) run [mount synthetic_fixture, hardware synthetic_test_only]"
    assert "ref pip-dorsal PIP_flex:" in out and "(push)" in out
    assert "feasible — synthetic mount, synthetic hardware" in out
    assert rep["reference_comparison"]["check"]["outcome"] == "pass"


def test_make_run_id_format():
    assert re.fullmatch(r"\d{8}T\d{6}Z-[0-9a-f]{8}", cli.make_run_id())
    assert cli.make_run_id() != cli.make_run_id()


def test_report_records_run_id_and_utc_timestamps(tmp_path, monkeypatch):
    monkeypatch.setattr(cli, "make_run_id", lambda: "rid-1")
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path), out) == 0
    rep = json.loads((out / "rid-1" / "report.json").read_text())
    assert rep["run_id"] == "rid-1"
    for key in ("started_utc", "finished_utc"):
        assert re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", rep[key])
    assert rep["started_utc"] <= rep["finished_utc"]
    assert rep["model"] == {"backend": "analytic", "sha256": None}
    assert rep["reference_comparison"] is None
    assert rep["reference_uncompared"] is None  # no reference declared


def test_per_pose_csv_is_written_with_rows(tmp_path):
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path, TWO_POSES), out) == 5
    text = (only_bundle(out) / "per_pose.csv").read_text(encoding="utf-8")
    assert text.splitlines()[0].startswith("case_id,candidate_id,pose_id,output,value,unit,status")
    assert "failed,missing_field" in text


def test_candidates_are_reported_with_their_sources_and_a_labelled_comparison(tmp_path):
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path), out) == 0
    rep = report_of(out)
    assert len(rep["summaries"]) == 1
    assert rep["comparison"]["label"] == "best among tested candidates"  # never "the best"
    assert rep["comparison"]["ranked"] == ["planar-1"] and "sources: synthetic_fixture" in rep["comparison"]["rationale"]
    summary = rep["summaries"][0]  # JSON form of a CandidateSummary
    assert summary["candidate_id"] == "planar-1" and summary["n_poses"] == 1
    assert summary["source"] == "synthetic_fixture" and "sampling_note" in summary
    (cand,) = rep["poses"][0]["candidates"]
    assert cand["geometry"]["source"] == "synthetic_fixture"
    assert rep["hardware_source"] == "synthetic_test_only"
    assert cand["feasibility"] == "feasible"
    assert cand["verdict"] == "feasible — synthetic mount, synthetic hardware"
    csv_text = (only_bundle(out) / "per_pose.csv").read_text(encoding="utf-8")
    assert "required_force:PIP_flex" in csv_text and "planar-1" in csv_text


@pytest.mark.opensim
def test_opensim_report_records_the_declared_reference_model_hash(tmp_path, model_path):
    assert cli.main(["run", "cases/first_case_load_only.json", "--out", str(tmp_path),
                     "--model", str(model_path)]) == 0
    rep = json.loads(next(tmp_path.glob("*/report.json")).read_text())
    assert rep["model"]["reference_model_sha256"] == ORIGINAL_MODEL_SHA


def test_synthetic_mount_case_has_its_own_id():
    ids = {p: json.loads(p.read_text(encoding="utf-8"))["case_id"]
           for p in (REPO / "cases" / "first_case_load_only.json", PIP_SYNTHETIC)}
    assert len(set(ids.values())) == 2
    assert ids[PIP_SYNTHETIC] == "wrist-pip-synthetic-001"


@pytest.mark.opensim
def test_declared_reference_hash_is_recorded_normalised(tmp_path, model_path):
    raw = json.loads((REPO / "cases" / "first_case_load_only.json").read_text(encoding="utf-8"))
    raw["model"]["reference_sha256"] = "  " + ORIGINAL_MODEL_SHA.upper() + " "
    case = tmp_path / "case.json"
    case.write_text(json.dumps(raw), encoding="utf-8")
    assert cli.main(["run", str(case), "--out", str(tmp_path / "o"), "--model", str(model_path)]) == 0
    assert report_of(tmp_path / "o")["model"]["reference_model_sha256"] == ORIGINAL_MODEL_SHA


@pytest.mark.parametrize("solver", ["single", "coupled"])
def test_cli_pose_range_varying_an_unknown_coordinate_exits_2_naming_the_base_pose(
    tmp_path, capsys, solver
):
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    raw.update(UNKNOWN_VARIED)
    raw["scope"]["solver"] = solver
    case = tmp_path / "case.json"
    case.write_text(json.dumps(raw), encoding="utf-8")
    out = tmp_path / "out"
    assert run_analytic(case, out) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: coordinate_not_found:")
    assert "(field: poses[0].values.bogus)" in err
    assert bundles(out) == []


def test_cli_pose_typo_exits_2(tmp_path, capsys):
    out = tmp_path / "out"
    case = write_case(tmp_path, [dict(ZERO), {"MCP2_flex": 0, "PIP_flx": 0, "DIP_flex": 0}])
    assert run_analytic(case, out) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: coordinate_not_found:")
    assert "(field: poses[1].values.PIP_flx)" in err
    assert "unexpected" not in err
    assert bundles(out) == []


def test_run_refuses_an_unwritable_out_before_running(tmp_path, capsys, monkeypatch):
    poses_set = []

    class Counting(PlanarFinger):
        def set_pose(self, values_rad, *, check_range=True):
            poses_set.append(values_rad)
            return super().set_pose(values_rad, check_range=check_range)

    monkeypatch.setattr(cli, "PlanarFinger", Counting)
    blocker = tmp_path / "a_file"
    blocker.write_text("x")
    assert run_analytic(write_case(tmp_path), blocker / "sub" / "out") == 2
    err = capsys.readouterr().err
    assert err.startswith("error: invalid_input:") and "(field: out)" in err
    assert poses_set == []
    assert blocker.read_text() == "x"


def test_run_creates_a_missing_out_folder_with_its_parents(tmp_path):
    out = tmp_path / "new" / "deeper" / "out"
    assert run_analytic(write_case(tmp_path), out) == 0
    assert (only_bundle(out) / "COMPLETE.json").is_file()


def test_a_run_stopped_at_preflight_removes_the_out_folders_it_made(tmp_path, capsys):
    case = write_case(tmp_path, [{"MCP2_flex": 0, "PIP_flx": 0, "DIP_flex": 0}])
    out = tmp_path / "fresh" / "deeper" / "out"
    assert run_analytic(case, out) == 2
    assert "error: coordinate_not_found:" in capsys.readouterr().err
    assert not (tmp_path / "fresh").exists()


def test_a_run_stopped_at_preflight_keeps_an_out_folder_that_already_existed(tmp_path):
    case = write_case(tmp_path, [{"MCP2_flex": 0, "PIP_flx": 0, "DIP_flex": 0}])
    parent = tmp_path / "mine"
    parent.mkdir()
    out = parent / "out"
    out.mkdir()
    assert run_analytic(case, out) == 2
    assert out.is_dir() and list(out.iterdir()) == []


def test_a_run_stopped_at_preflight_removes_only_the_new_part_of_the_out_path(tmp_path):
    case = write_case(tmp_path, [{"MCP2_flex": 0, "PIP_flx": 0, "DIP_flex": 0}])
    parent = tmp_path / "mine"
    parent.mkdir()
    assert run_analytic(case, parent / "new" / "out") == 2
    assert parent.is_dir() and list(parent.iterdir()) == []


def test_a_failed_bundle_write_never_removes_a_folder_with_something_in_it(
    tmp_path, monkeypatch
):
    def half_written(report, out_root, *a, **k):
        (out_root / ".tmp-left").mkdir()
        raise OSError("disk full")

    monkeypatch.setattr(cli, "write_bundle", half_written)
    out = tmp_path / "fresh" / "out"
    assert run_analytic(write_case(tmp_path), out) == 1
    assert (out / ".tmp-left").is_dir()


def test_folder_cleanup_never_raises_so_the_original_error_is_reported():
    # a path the OS cannot even name (embedded NUL) raises ValueError, not OSError; the
    # contract is only that the cleanup returns quietly
    cli._remove_empty_folders([Path("bad\0name")])


def test_folder_cleanup_skips_a_folder_that_was_never_made(tmp_path):
    # mkdir(parents=True) can make the parent and then fail on the child (a name the OS
    # refuses), so the deepest listed folder may not exist while its parent does
    parent = tmp_path / "made"
    parent.mkdir()
    cli._remove_empty_folders([parent / "never-made", parent])
    assert not parent.exists()


@pytest.mark.skipif(
    sys.platform != "win32", reason="'<' is a legal file-name character off Windows"
)
def test_an_out_folder_with_a_refused_name_leaves_no_parent_behind(tmp_path, capsys):
    out = tmp_path / "fresh" / "a<b" / "out"
    assert run_analytic(write_case(tmp_path), out) == 2
    assert "cannot create --out" in capsys.readouterr().err
    assert not (tmp_path / "fresh").exists()


def test_an_out_path_the_os_cannot_name_is_exit_2(tmp_path, capsys):
    assert run_analytic(write_case(tmp_path), "bad\0out") == 2
    err = capsys.readouterr().err
    assert "invalid_input" in err and "(field: out)" in err and "unexpected" not in err


@pytest.mark.parametrize("command, flag", [("smoke", "--json-out"), ("audit", "--out")])
def test_a_smoke_or_audit_output_the_os_cannot_name_is_exit_2(tmp_path, capsys, command, flag):
    model = tmp_path / "m.osim"  # stand-in: the guard refuses before any model is loaded
    model.write_text("<OpenSimDocument/>")
    assert cli.main([command, str(model), flag, "bad\0out.json"]) == 2
    err = capsys.readouterr().err
    assert "invalid_input" in err and f"(field: {flag[2:]})" in err and "unexpected" not in err


def test_an_interrupt_before_the_bundle_removes_the_out_folders_it_made(tmp_path, monkeypatch):
    def interrupted(*a, **k):
        raise KeyboardInterrupt

    monkeypatch.setattr(cli, "run_pipeline", interrupted)
    assert run_analytic(write_case(tmp_path), tmp_path / "fresh" / "out") == 1
    assert not (tmp_path / "fresh").exists()


def test_a_failed_bundle_write_that_left_nothing_removes_the_out_folders_it_made(
    tmp_path, monkeypatch
):
    def failed(*a, **k):
        raise OSError("disk full")

    monkeypatch.setattr(cli, "write_bundle", failed)
    assert run_analytic(write_case(tmp_path), tmp_path / "fresh" / "out") == 1
    assert not (tmp_path / "fresh").exists()


def test_bad_case_file_leaves_no_out_folder(tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text("{not json", encoding="utf-8")
    out = tmp_path / "out"
    assert run_analytic(bad, out) == 2
    assert not out.exists()


@pytest.mark.parametrize("command, option", [("smoke", "--json-out"), ("audit", "--out")])
def test_help_says_a_single_file_output_is_overwritten(command, option, capsys):
    with pytest.raises(SystemExit):
        cli._build_parser().parse_args([command, "--help"])
    help_text = " ".join(capsys.readouterr().out.split())
    assert f"{option} PATH (overwritten if it exists)" in help_text


def test_an_analytic_sweep_writes_series_csv(tmp_path, capsys):
    case = tmp_path / "sweep.json"
    case.write_text(json.dumps(sweep_raw(FLIP_GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 20, "step": 10, "unit": "deg"}}})))
    assert cli.main(["run", str(case), "--out", str(tmp_path / "out"), "--backend", "analytic"]) == 0
    (bundle,) = [p for p in (tmp_path / "out").iterdir() if not p.name.startswith(".")]
    assert (bundle / "COMPLETE.json").is_file()
    with open(bundle / "series.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert [r["pose_id"] for r in rows] == ["ref", "grid-0001", "grid-0002", "grid-0003"]
    assert all(r["force_N"] and r["status"] == "ok" and r["source"] == "synthetic_fixture" for r in rows)
    out = capsys.readouterr().out
    assert "4 pose(s)" in out
    assert "summary" in out and "synthetic_fixture" in out


# ------------------------------------------------------------------ input errors


def test_cli_output_exists_exit_2(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "make_run_id", lambda: "fixed-run")
    out = tmp_path / "out"
    existing = out / "fixed-run"
    existing.mkdir(parents=True)
    (existing / "keep.txt").write_text("mine")
    assert run_analytic(write_case(tmp_path), out) == 2
    assert [p.name for p in existing.iterdir()] == ["keep.txt"]
    assert (existing / "keep.txt").read_text() == "mine"
    assert "error: output_exists:" in capsys.readouterr().err


def test_cli_preflight_typo_exit_2(tmp_path, capsys):
    case = write_case(tmp_path, **{"load.force_frame": "iphalanx3"})
    out = tmp_path / "out"
    assert run_analytic(case, out) == 2
    assert not out.exists() or list(out.iterdir()) == []
    err = capsys.readouterr().err
    assert err.startswith("error: body_not_found:") and "iphalanx3" in err


def test_cli_invalid_case_exit_2(tmp_path, capsys):
    bad = tmp_path / "nan.json"
    bad.write_text(FIXTURE.read_text(encoding="utf-8").replace('"force": [0.0, -1.0, 0.0]',
                                                               '"force": [NaN, -1.0, 0.0]'))
    out = tmp_path / "out"
    assert run_analytic(bad, out) == 2
    assert not out.exists() or list(out.iterdir()) == []
    assert "error: invalid_input:" in capsys.readouterr().err


def test_unknown_subcommand_is_exit_2():
    assert cli.main(["nonsense"]) == 2


def test_audit_refuses_to_overwrite_the_model(tmp_path):
    dummy = tmp_path / "d.osim"
    dummy.write_text("x")
    assert cli.main(["audit", str(dummy), "--out", str(dummy)]) == 2
    assert dummy.read_text() == "x"


def test_out_is_a_file_exit_2_before_anything_runs(tmp_path, capsys):
    out = tmp_path / "afile"
    out.write_text("x")
    # the case path does not even exist: --out is checked first
    code = cli.main(["run", str(tmp_path / "nocase.json"), "--out", str(out), "--backend", "analytic"])
    assert code == 2
    err = capsys.readouterr().err
    assert err.startswith("error: invalid_input:") and "(field: out)" in err
    assert out.read_text() == "x"


def test_existing_run_dir_detected_before_the_pipeline_runs(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "make_run_id", lambda: "fixed-run")
    called = []
    monkeypatch.setattr(cli, "run_pipeline", lambda *a, **k: called.append(1))
    out = tmp_path / "out"
    (out / "fixed-run").mkdir(parents=True)
    assert run_analytic(write_case(tmp_path), out) == 2
    assert called == []
    assert "error: output_exists:" in capsys.readouterr().err


def test_existing_tmp_dir_detected_before_the_pipeline_runs(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "make_run_id", lambda: "fixed-run")
    called = []
    monkeypatch.setattr(cli, "run_pipeline", lambda *a, **k: called.append(1))
    out = tmp_path / "out"
    (out / ".tmp-fixed-run").mkdir(parents=True)
    assert run_analytic(write_case(tmp_path), out) == 2
    assert called == []
    assert "error: output_exists:" in capsys.readouterr().err


def test_wrong_reference_model_hash_exit_2_before_any_pose(tmp_path, capsys):
    case = write_case(tmp_path, **{"model.reference_sha256": "66" * 32})
    out = tmp_path / "out"
    assert run_analytic(case, out) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: invalid_input:") and "model.reference_sha256" in err
    assert bundles(out) == []


def test_default_reference_dir_is_the_repo_reference_dir():
    from griplab import reference

    assert reference.DEFAULT_REFERENCE_PATH.parent.parent == REPO / "reference"


@pytest.mark.parametrize("sub", ["", "first-case"])
def test_audit_refuses_a_target_inside_the_reference_dir(tmp_path, fake_reference_dir, capsys, sub):
    model = tmp_path / "m.osim"
    model.write_text("x")
    target = fake_reference_dir / sub / "audit.json"
    assert cli.main(["audit", str(model), "--out", str(target)]) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: invalid_input:") and "(field: out)" in err and "reference" in err
    assert not target.exists()


@pytest.mark.parametrize("sub", ["", "first-case"])
def test_smoke_refuses_a_json_out_inside_the_reference_dir(tmp_path, fake_reference_dir, capsys, sub):
    model = tmp_path / "m.osim"
    model.write_text("x")
    target = fake_reference_dir / sub / "smoke.json"
    assert cli.main(["smoke", str(model), "--json-out", str(target)]) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: invalid_input:") and "(field: json-out)" in err and "reference" in err
    assert not target.exists()


def test_reference_dir_check_resolves_dotdot_paths(tmp_path, fake_reference_dir, capsys):
    model = tmp_path / "m.osim"
    model.write_text("x")
    sneaky = tmp_path / "elsewhere" / ".." / "repo" / "reference" / "audit.json"
    assert cli.main(["audit", str(model), "--out", str(sneaky)]) == 2
    assert "(field: out)" in capsys.readouterr().err
    assert not (fake_reference_dir / "audit.json").exists()


def test_run_refuses_an_out_dir_under_reference_before_writing(tmp_path, fake_reference_dir, capsys):
    # Uses the fake reference dir (like the smoke/audit tests) so a regression can never write
    # into the real, preserved reference/ directory.
    ref_dir = fake_reference_dir
    before = sorted(p.name for p in ref_dir.rglob("*"))
    target = ref_dir / "first-case" / "cp3-refusal-probe"
    code = cli.main(["run", str(write_case(tmp_path)), "--out", str(target), "--backend", "analytic"])
    assert code == 2
    err = capsys.readouterr().err
    assert err.startswith("error: invalid_input:") and "(field: out)" in err and "reference" in err
    assert not target.exists()
    assert sorted(p.name for p in ref_dir.rglob("*")) == before
    # the reference directory itself is refused too
    assert cli.main(["run", str(write_case(tmp_path)), "--out", str(ref_dir),
                     "--backend", "analytic"]) == 2


EXTENDED_LENGTH_PREFIX = "\\\\?\\"


def _unc_admin_share(path: Path) -> str:
    """The loopback admin-share form (\\\\localhost\\<drive>$\\...) of an absolute local path."""
    s = str(path.resolve())
    return "\\\\localhost\\" + s[0] + "$" + s[2:]


@pytest.mark.skipif(
    sys.platform != "win32", reason="extended-length and UNC paths are Windows forms"
)
@pytest.mark.parametrize(
    "form", ["extended_reference", "extended_model", "unc_model", "unc_reference_deeper"]
)
def test_guard_refuses_extended_length_and_unc_forms(tmp_path, fake_reference_dir, form):
    from griplab.reference import refuse_protected_output

    model = tmp_path / "m.osim"
    model.write_text("x")
    ref = fake_reference_dir.resolve()
    if form.startswith("unc") and not os.path.exists(_unc_admin_share(ref)):
        pytest.skip("the drive's admin share is not reachable on this machine")
    target = {
        "extended_reference": EXTENDED_LENGTH_PREFIX + str(ref) + "\\z",
        "extended_model": EXTENDED_LENGTH_PREFIX + str(model.resolve()),
        "unc_model": _unc_admin_share(model),
        "unc_reference_deeper": _unc_admin_share(ref) + "\\new\\deeper\\file",
    }[form]
    with pytest.raises(GripLabError) as e:
        refuse_protected_output(Path(target), model, "out")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "out"
    assert not (ref / "z").exists() and not (ref / "new").exists()
    assert model.read_text() == "x"


def test_guard_refuses_a_hard_link_to_the_model(tmp_path):
    from griplab.reference import refuse_protected_output

    model = tmp_path / "m.osim"
    model.write_text("x")
    link = tmp_path / "elsewhere" / "linked.json"
    link.parent.mkdir()
    try:
        os.link(model, link)
    except (OSError, NotImplementedError, AttributeError) as exc:
        pytest.skip(f"hard links are not supported on this file system: {exc}")
    with pytest.raises(GripLabError) as e:
        refuse_protected_output(link, model, "out")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "out"
    assert model.read_text() == "x"


def test_single_solver_with_two_targets_exits_2(tmp_path, capsys):
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path, **TWO_TARGETS), out) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: unsupported_scope:") and "scope.solver" in err
    assert not out.exists() or list(out.iterdir()) == []


def test_same_body_candidate_exits_2(tmp_path, capsys):
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    (cand,) = raw["candidates"]
    cand["b"]["body"] = cand["a"]["body"]
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path, candidates=[cand]), out) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: same_body:") and "candidates[0].b.body" in err


def test_load_on_ground_gives_the_ground_message(tmp_path, capsys):
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path, **{"load.body": "ground"}), out) == 2
    err = capsys.readouterr().err
    assert "a load applied to ground does nothing" in err and "load.body" in err
    assert "body_not_found" not in err


# ------------------------------------------------------------------ environment


def test_cli_missing_model_exit_2(tmp_path, capsys):
    out = tmp_path / "out"
    code = cli.main(["run", str(FIXTURE), "--out", str(out), "--backend", "opensim",
                     "--model", str(tmp_path / "missing.osim")])
    assert code == 2
    assert "error: model_not_found:" in capsys.readouterr().err


def test_model_must_end_in_osim(tmp_path, capsys):
    odd = tmp_path / "model.txt"
    odd.write_text("x")
    code = cli.main(["run", str(FIXTURE), "--out", str(tmp_path / "o"), "--model", str(odd)])
    assert code == 2 and "error: invalid_input:" in capsys.readouterr().err


def test_no_model_anywhere_exit_2(tmp_path, monkeypatch, capsys):
    monkeypatch.delenv("GRIPLAB_MODEL", raising=False)
    code = cli.main(["run", str(FIXTURE), "--out", str(tmp_path / "o")])
    assert code == 2 and "error: model_not_found:" in capsys.readouterr().err


def test_model_path_order_flag_then_case_then_env(tmp_path, monkeypatch):
    env_model = tmp_path / "env.osim"
    case_model = tmp_path / "case.osim"
    flag_model = tmp_path / "flag.osim"
    for p in (env_model, case_model, flag_model):
        p.write_text("x")
    monkeypatch.setenv("GRIPLAB_MODEL", str(env_model))
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    raw["model"]["path"] = str(case_model)
    with_path = parse_case(raw)
    without = parse_case(json.loads(FIXTURE.read_text(encoding="utf-8")))
    assert cli.resolve_model_path(with_path, str(flag_model)) == flag_model.resolve()
    assert cli.resolve_model_path(with_path, None) == case_model.resolve()
    assert cli.resolve_model_path(without, None) == env_model.resolve()


@pytest.fixture(scope="module")
def python_m_run(tmp_path_factory):
    """One real ``python -m griplab.cli run``, shared by the two tests that look at it."""
    out = tmp_path_factory.mktemp("python_m")
    done = subprocess.run(
        [sys.executable, "-m", "griplab.cli", "run", str(FIXTURE), "--out", str(out),
         "--backend", "analytic"],
        capture_output=True, cwd=REPO,
    )
    return done, out


@pytest.mark.xdist_group("python_m_run")
def test_python_m_griplab_cli_runs(python_m_run):
    done, out = python_m_run
    assert done.returncode == 0, done.stdout + done.stderr
    assert len(bundles(out)) == 1


def test_cli_module_does_not_import_opensim_for_analytic_runs(tmp_path):
    code = (
        "import sys; from griplab import cli; "
        f"rc = cli.main(['run', r'{FIXTURE}', '--out', r'{tmp_path}', '--backend', 'analytic']); "
        "ok = {'griplab.osim', 'griplab.osim.environment'}; "  # pure; shared environment_identity
        "bad = [m for m in sys.modules if m == 'opensim' or (m.startswith('griplab.osim') and m not in ok)]; "
        "print(rc, bad)"
    )
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=REPO)
    assert done.stdout.strip().endswith("0 []"), done.stdout + done.stderr


def test_smoke_missing_model_exit_2(tmp_path, capsys):
    assert cli.main(["smoke", str(tmp_path / "nope.osim")]) == 2
    assert "error: model_not_found:" in capsys.readouterr().err


def test_smoke_hash_mismatch_exit_3(tmp_path):
    dummy = tmp_path / "d.osim"
    dummy.write_text("x")
    assert cli.main(["smoke", str(dummy), "--expected-sha256", GOOD_SHA]) == 3


def test_audit_missing_model_exit_2(tmp_path):
    assert cli.main(["audit", str(tmp_path / "nope.osim"), "--out", str(tmp_path / "a.json")]) == 2
    assert not (tmp_path / "a.json").exists()


@pytest.mark.opensim
def test_smoke_prints_identity_and_counts(model_path, tmp_path, capsys):
    out = tmp_path / "smoke.json"
    assert cli.main(["smoke", str(model_path), "--json-out", str(out)]) == 0
    printed = json.loads(capsys.readouterr().out)
    written = json.loads(out.read_text(encoding="utf-8"))
    assert printed == written
    assert printed["opensim_version"].startswith("4.6")
    assert printed["hash_status"] == "unchecked" and len(printed["sha256"]) == 64
    assert printed["n_bodies"] > 0 and printed["n_independent_coordinates"] > 0
    assert printed["n_coordinates"] >= printed["n_independent_coordinates"]
    assert "PIP_flex" in printed["independent_coordinates"]


@pytest.mark.opensim
def test_smoke_expected_hash_match(model_path, capsys):
    from griplab.osim.environment import sha256_of_file

    assert cli.main(["smoke", str(model_path), "--expected-sha256", sha256_of_file(model_path)]) == 0
    assert json.loads(capsys.readouterr().out)["hash_status"] == "match"


@pytest.mark.opensim
def test_audit_writes_json(model_path, tmp_path):
    out = tmp_path / "sub" / "audit.json"
    assert cli.main(["audit", str(model_path), "--out", str(out)]) == 0
    data = json.loads(out.read_text(encoding="utf-8"))
    assert data["suitability"]["static_external_load"] == "supported"
    assert any(c["name"] == "PIP_flex" for c in data["coordinates"])


def test_main_does_not_touch_global_streams(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(sys.stdout, "reconfigure", lambda **k: calls.append(k), raising=False)
    monkeypatch.setattr(sys.stderr, "reconfigure", lambda **k: calls.append(k), raising=False)
    assert run_analytic(write_case(tmp_path), tmp_path / "out") == 0
    assert calls == []


def test_entry_configures_streams_as_utf8_replace(monkeypatch):
    calls = []
    monkeypatch.setattr(sys.stdout, "reconfigure", lambda **k: calls.append(k), raising=False)
    monkeypatch.setattr(sys.stderr, "reconfigure", lambda **k: calls.append(k), raising=False)
    monkeypatch.setattr(cli, "main", lambda argv=None: 7)
    assert cli.entry() == 7
    assert calls == [{"encoding": "utf-8", "errors": "replace"}] * 2


@pytest.mark.xdist_group("python_m_run")
def test_python_m_prints_units_as_utf8(python_m_run):
    done, _ = python_m_run
    assert done.returncode == 0
    assert "N·m".encode("utf-8") in done.stdout


def test_analytic_run_logs_that_a_model_is_ignored(tmp_path, capsys):
    out = tmp_path / "out"
    code = cli.main(["run", str(FIXTURE), "--out", str(out), "--backend", "analytic",
                     "--model", str(tmp_path / "whatever.osim")])
    assert code == 0
    assert any("the given model is ignored" in x for x in report_of(out)["logs"])
    assert "the given model is ignored" in capsys.readouterr().out


def test_analytic_run_logs_ignored_case_model_path(tmp_path):
    case = write_case(tmp_path, **{"model.path": str(tmp_path / "x.osim")})
    out = tmp_path / "out"
    assert run_analytic(case, out) == 0
    assert any("the given model is ignored" in x for x in report_of(out)["logs"])


def test_analytic_run_without_model_has_no_ignore_note(tmp_path):
    out = tmp_path / "out"
    assert run_analytic(write_case(tmp_path), out) == 0
    assert not any("ignored" in x for x in report_of(out)["logs"])
