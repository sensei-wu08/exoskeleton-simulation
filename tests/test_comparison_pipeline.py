"""The comparison inside the pipeline, the report and the CLI summary (G8.5)."""
import json

from griplab import cli
from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.compare import LABEL, Comparison
from griplab.core.states import Reason
from griplab.pipeline import run_pipeline
from griplab.report import build_report
from fixtures.planar import planar_sweep_raw, raw_analytic

# Generous synthetic ratings, so the planar flip fixture is feasible rather than unassessed.
SYN_HW = {"id": "synthetic-actuator-v0", "max_push": 1e9, "max_pull": 1e9, "force_unit": "N",
          "min_length": 0, "max_length": 1000, "stroke": 1000, "length_unit": "mm",
          "speed": None, "source": "synthetic_test_only"}


def test_pipeline_sets_the_comparison_when_there_are_summaries():
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert isinstance(run.comparison, Comparison)
    assert run.comparison.ranked == ("planar-1",) and run.comparison.label == LABEL
    assert "sources: synthetic_fixture" in run.comparison.rationale


def test_a_push_only_candidate_on_the_flip_is_ineligible_for_the_direction_reason():
    raw = planar_sweep_raw(hardware=SYN_HW)
    raw["candidates"][0]["allowed_direction"] = "push"
    run = run_pipeline(parse_case(raw), PlanarFinger())
    assert run.comparison.ranked == ()
    # the summary checks alone (stroke, force limit) pass here, so the reasons come from the poses
    # (the pulled torque is also left unassisted, hence the residual reason)
    reasons = run.comparison.ineligible["planar-1"]
    assert reasons[0] is Reason.DIRECTION_NOT_ALLOWED and Reason.RESIDUAL_EXCEEDS_TOLERANCE in reasons
    assert run.summaries[0].reasons == reasons


def _timed_raw(speed, unit="mm/s"):
    hw = {**SYN_HW, "speed": speed, "speed_unit": unit if speed is not None else None}
    hw = {k: v for k, v in hw.items() if v is not None or k == "speed"}
    pose_range = {"base": "ref", "mode": "coordinated", "samples": 5, "duration_s": 2,
                  "vary": {"PIP_flex": {"start": 0, "stop": 20, "unit": "deg"}}}
    return planar_sweep_raw(hardware=hw, pose_range=pose_range)


def test_a_timed_path_over_the_speed_rating_is_infeasible_and_never_ranked():  # CP4 I1
    run = run_pipeline(parse_case(_timed_raw(0.5)), PlanarFinger())  # 0.5 mm/s; the path moves at about 0.95 mm/s
    (s,) = run.summaries
    assert s.max_length_rate_m_per_s is not None and s.max_length_rate_m_per_s > 0.0005
    assert s.feasibility.value == "infeasible" and Reason.SPEED_EXCEEDED in s.reasons
    assert run.comparison.ranked == ()
    assert Reason.SPEED_EXCEEDED in run.comparison.ineligible["planar-1"]


def test_a_timed_path_with_no_speed_rating_is_unassessed_and_never_ranked():  # CP4 I1
    run = run_pipeline(parse_case(_timed_raw(None)), PlanarFinger())
    (s,) = run.summaries
    assert s.max_length_rate_m_per_s is not None and s.feasibility.value == "unassessed"
    assert run.comparison.ranked == () and run.comparison.unassessed == ("planar-1",)


def test_a_timed_path_under_the_speed_rating_is_ranked():  # CP4 I1
    run = run_pipeline(parse_case(_timed_raw(1000.0)), PlanarFinger())  # 1 m/s
    assert run.summaries[0].feasibility.value == "feasible" and run.comparison.ranked == ("planar-1",)


def test_pipeline_without_hardware_ranks_nobody():
    run = run_pipeline(parse_case(planar_sweep_raw()), PlanarFinger())  # no hardware: stroke unassessed
    assert run.comparison.ranked == () and run.comparison.unassessed == ("planar-1",)


def test_pipeline_leaves_the_comparison_none_without_candidates():
    raw = raw_analytic()
    raw["candidates"] = []
    run = run_pipeline(parse_case(raw), PlanarFinger())
    assert run.summaries == [] and run.comparison is None


def test_report_carries_the_comparison():
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    rep = build_report(run, run_id="r", started_utc="a", finished_utc="b", model_identity={}, environment={})
    c = rep["comparison"]
    assert c["label"] == "best among tested candidates" and c["ranked"] == ["planar-1"]
    assert c["objective"] == "min_peak_force" and c["ineligible"] == {} and c["unassessed"] == []
    assert "physical_validation unassessed" in c["rationale"]


def _run_cli(tmp_path, raw, name, capsys):
    case = tmp_path / f"{name}.json"
    case.write_text(json.dumps(raw))
    code = cli.main(["run", str(case), "--out", str(tmp_path / f"out-{name}"), "--backend", "analytic"])
    return code, capsys.readouterr().out.splitlines()


def test_cli_prints_an_honest_comparison_line(tmp_path, capsys):
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "ranked", capsys)
    assert code == 0
    (line,) = [ln for ln in lines if ln.startswith("comparison:")]
    assert line == "comparison: best among tested candidates: planar-1 [synthetic_fixture]"


def test_cli_comparison_line_names_nobody_when_nothing_is_feasible(tmp_path, capsys):
    code, lines = _run_cli(tmp_path, planar_sweep_raw(), "none", capsys)
    assert code == 0
    (line,) = [ln for ln in lines if ln.startswith("comparison:")]
    assert line == ("comparison: best among tested candidates: none "
                    "(1 unassessed, 0 infeasible, not ranked) [synthetic_fixture]")


def test_cli_single_pose_run_with_candidates_also_prints_the_comparison_line(tmp_path, capsys):
    code, lines = _run_cli(tmp_path, raw_analytic(), "one", capsys)
    assert code == 0
    (line,) = [ln for ln in lines if ln.startswith("comparison:")]
    assert line.startswith("comparison: best among tested candidates:") and line.endswith("[synthetic_fixture]")


def test_a_refused_comparison_leaves_none_and_a_log_line_and_the_run_goes_on(monkeypatch):
    import griplab.pipeline as pipeline
    from griplab.core.states import Execution, GripLabError

    def refuse(summaries):
        raise GripLabError(Reason.INVALID_INPUT, "candidate 'x' is infeasible but records no reason", "summaries")

    monkeypatch.setattr(pipeline, "compare_candidates", refuse)
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert run.comparison is None and run.execution is Execution.COMPLETED and run.summaries
    assert "comparison not made: candidate 'x' is infeasible but records no reason" in run.logs


def test_cli_still_writes_the_bundle_when_the_comparison_is_refused(tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline
    from griplab.core.states import GripLabError

    monkeypatch.setattr(pipeline, "compare_candidates",
                        lambda s: (_ for _ in ()).throw(GripLabError(Reason.INVALID_INPUT, "boom", "summaries")))
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "refused", capsys)
    assert code == 0 and "note: comparison not made: boom" in lines
    assert not any(ln.startswith("comparison:") for ln in lines)
    (bundle,) = [p for p in (tmp_path / "out-refused").iterdir() if not p.name.startswith(".")]
    assert (bundle / "COMPLETE.json").is_file()


def _boom_summaries(exc):
    def boom(run):
        raise exc

    return boom


def test_a_failing_summary_keeps_the_finished_poses_and_logs_it(monkeypatch):
    import griplab.pipeline as pipeline
    from griplab.core.states import Execution, GripLabError

    monkeypatch.setattr(
        pipeline, "summarise_run", _boom_summaries(GripLabError(Reason.INVALID_INPUT, "bad summary", "x"))
    )
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert run.summaries == [] and run.comparison is None
    assert run.execution is Execution.COMPLETED and len(run.poses) == 20
    assert "summaries not made: bad summary" in run.logs


def test_an_unexpected_summary_bug_never_loses_the_finished_poses(monkeypatch):
    import griplab.pipeline as pipeline

    monkeypatch.setattr(pipeline, "summarise_run", _boom_summaries(ZeroDivisionError("oops")))
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert run.summaries == [] and run.comparison is None and len(run.poses) == 20
    # the log says it was a bug, not a refused input
    (line,) = [ln for ln in run.logs if ln.startswith("summaries not made:")]
    assert "unexpected error" in line and "ZeroDivisionError" in line and "oops" in line


def test_a_failing_summary_after_an_interrupted_run_keeps_the_interrupt_state(monkeypatch):
    import griplab.pipeline as pipeline
    from griplab.core.states import Execution

    monkeypatch.setattr(pipeline, "summarise_run", _boom_summaries(RuntimeError("x")))
    monkeypatch.setattr(pipeline, "preflight", lambda case, backend: (_ for _ in ()).throw(KeyboardInterrupt()))
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert run.execution is Execution.FAILED and run.summaries == [] and run.comparison is None
    assert Reason.CANCELLED.value in run.logs and any(ln.startswith("summaries not made:") for ln in run.logs)


def test_cli_still_writes_the_bundle_when_the_summary_fails(tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline

    monkeypatch.setattr(pipeline, "summarise_run", _boom_summaries(RuntimeError("oops")))
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "nosummary", capsys)
    assert code == 0
    assert not any(ln.startswith("comparison:") for ln in lines)
    (bundle,) = [p for p in (tmp_path / "out-nosummary").iterdir() if not p.name.startswith(".")]
    assert (bundle / "COMPLETE.json").is_file()
    report = json.loads((bundle / "report.json").read_text(encoding="utf-8"))
    assert report["summaries"] == [] and report["comparison"] is None
    assert any(msg.startswith("summaries not made:") for msg in report["logs"])
