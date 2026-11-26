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
    assert code == 7 and "note: comparison not made: boom" in lines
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
    assert code == 7
    assert not any(ln.startswith("comparison:") for ln in lines)
    (bundle,) = [p for p in (tmp_path / "out-nosummary").iterdir() if not p.name.startswith(".")]
    assert (bundle / "COMPLETE.json").is_file()
    report = json.loads((bundle / "report.json").read_text(encoding="utf-8"))
    assert report["summaries"] == [] and report["comparison"] is None
    assert any(msg.startswith("summaries not made:") for msg in report["logs"])


# ------------------------------------------------------------------ post-processing errors are visible

POST_HEAD = "COMPLETED WITH POST-PROCESSING ERRORS: 20 pose(s) run, "


def _refuse_comparison(monkeypatch, message="boom"):
    import griplab.pipeline as pipeline
    from griplab.core.states import GripLabError

    def refuse(summaries):
        raise GripLabError(Reason.INVALID_INPUT, message, "summaries")

    monkeypatch.setattr(pipeline, "compare_candidates", refuse)


def _fail_summaries(monkeypatch, exc=None):
    import griplab.pipeline as pipeline

    monkeypatch.setattr(pipeline, "summarise_run", _boom_summaries(exc or RuntimeError("oops")))


def _report_of(tmp_path, name):
    (bundle,) = [p for p in (tmp_path / f"out-{name}").iterdir() if not p.name.startswith(".")]
    return json.loads((bundle / "report.json").read_text(encoding="utf-8"))


def test_head_line_says_so_when_the_comparison_was_not_made(tmp_path, capsys, monkeypatch):
    _refuse_comparison(monkeypatch)
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "cmp", capsys)
    assert code == 7
    assert lines[0] == POST_HEAD + "comparison not made [synthetic_fixture]"
    assert not lines[0].startswith("OK:")
    assert "note: comparison not made: boom" in lines  # the log line stays


def test_head_line_says_so_when_the_summaries_were_not_made(tmp_path, capsys, monkeypatch):
    _fail_summaries(monkeypatch)
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "sum", capsys)
    assert code == 7
    # no summaries means no comparison either: both are named, never just one
    assert lines[0] == POST_HEAD + "summaries not made, comparison not made [synthetic_fixture]"
    assert not lines[0].startswith("OK:")
    assert any(ln.startswith("note: summaries not made: unexpected error: RuntimeError: oops") for ln in lines)


def test_head_line_names_both_failures_for_a_refused_summary_too(tmp_path, capsys, monkeypatch):
    from griplab.core.states import GripLabError

    _fail_summaries(monkeypatch, GripLabError(Reason.INVALID_INPUT, "bad summary", "x"))
    _refuse_comparison(monkeypatch)  # never reached: nothing to compare
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "both", capsys)
    assert code == 7
    assert lines[0] == POST_HEAD + "summaries not made, comparison not made [synthetic_fixture]"


def test_failure_names_come_in_a_fixed_order_for_each_combination():
    from griplab.cli import _post_processing_failures

    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert _post_processing_failures(run) == []
    run.post_processing = {"comparison": "x"}
    assert _post_processing_failures(run) == ["comparison"]
    run.post_processing = {"comparison": "x", "summaries": "y"}
    assert _post_processing_failures(run) == ["summaries", "comparison"]
    run.post_processing = {"summaries": "y"}
    assert _post_processing_failures(run) == ["summaries"]


def test_a_post_processing_failure_exits_7(tmp_path, capsys, monkeypatch):
    _fail_summaries(monkeypatch)
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "exit", capsys)
    assert code == 7
    assert lines[0].startswith("COMPLETED WITH POST-PROCESSING ERRORS:")


def test_a_failed_comparison_alone_also_exits_7(tmp_path, capsys, monkeypatch):
    _refuse_comparison(monkeypatch)
    code, _ = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "exitcmp", capsys)
    assert code == 7


def test_a_clean_sweep_still_exits_0(tmp_path, capsys):
    code, _ = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "exitok", capsys)
    assert code == 0


def _partial_raw():
    raw = raw_analytic()
    raw["poses"].append({"id": "bad", "unit": "deg", "time_s": None,
                         "values": {"MCP2_flex": 0, "PIP_flex": 0}})  # lacks DIP: this pose fails
    return raw


def test_partial_outranks_the_post_processing_head_but_the_line_is_still_printed(tmp_path, capsys, monkeypatch):
    _refuse_comparison(monkeypatch)
    code, lines = _run_cli(tmp_path, _partial_raw(), "partial", capsys)
    assert code == 5
    assert lines[0] == "PARTIAL: 1 of 2 poses failed"
    assert lines[1] == "POST-PROCESSING ERRORS: comparison not made: boom"


def test_partial_with_failed_summaries_prints_the_post_processing_line_right_after_the_head(
        tmp_path, capsys, monkeypatch):
    _fail_summaries(monkeypatch)
    code, lines = _run_cli(tmp_path, _partial_raw(), "partial2", capsys)
    assert code == 5 and lines[0] == "PARTIAL: 1 of 2 poses failed"
    assert lines[1] == (
        "POST-PROCESSING ERRORS: summaries not made: unexpected error: RuntimeError: oops;"
        " comparison not made: summaries were not made"
    )


def test_failed_run_outranks_the_post_processing_head_too(tmp_path, capsys, monkeypatch):
    _fail_summaries(monkeypatch)
    raw = _partial_raw()
    raw["poses"] = raw["poses"][1:]  # only the failing pose is left
    code, lines = _run_cli(tmp_path, raw, "failedrun", capsys)
    assert code == 1 and lines[0].startswith("FAILED:")
    assert lines[1].startswith("POST-PROCESSING ERRORS: summaries not made:")


def test_a_clean_run_has_no_post_processing_line(tmp_path, capsys):
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "clean", capsys)
    assert code == 0 and lines[0].startswith("OK:")
    assert not any("POST-PROCESSING" in ln for ln in lines)


def test_report_post_processing_is_ok_for_a_normal_run(tmp_path, capsys):
    _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "okrun", capsys)
    assert _report_of(tmp_path, "okrun")["post_processing"] == {
        "summaries": {"status": "ok", "reason": None},
        "comparison": {"status": "ok", "reason": None},
    }


def test_report_post_processing_for_a_single_pose_run_with_a_candidate(tmp_path, capsys):
    # a single pose still gets a summary (the CLI only prints it for several poses) and a comparison
    _run_cli(tmp_path, raw_analytic(), "onepose", capsys)
    pp = _report_of(tmp_path, "onepose")["post_processing"]
    assert pp["summaries"]["status"] == "ok" and pp["comparison"]["status"] == "ok"


def test_report_post_processing_is_not_applicable_without_candidates(tmp_path, capsys):
    raw = raw_analytic()
    raw["candidates"] = []
    code, lines = _run_cli(tmp_path, raw, "nocand", capsys)
    assert code == 0 and lines[0].startswith("OK:")
    assert _report_of(tmp_path, "nocand")["post_processing"] == {
        "summaries": {"status": "not_applicable", "reason": None},
        "comparison": {"status": "not_applicable", "reason": None},
    }


def test_report_records_a_failed_comparison_with_its_message(tmp_path, capsys, monkeypatch):
    _refuse_comparison(monkeypatch, "candidate 'x' is infeasible but records no reason")
    _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "rcmp", capsys)
    pp = _report_of(tmp_path, "rcmp")["post_processing"]
    assert pp["summaries"] == {"status": "ok", "reason": None}
    assert pp["comparison"] == {"status": "failed", "reason": "candidate 'x' is infeasible but records no reason"}


def test_report_records_failed_summaries_and_the_comparison_that_followed(tmp_path, capsys, monkeypatch):
    _fail_summaries(monkeypatch)
    _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "rsum", capsys)
    pp = _report_of(tmp_path, "rsum")["post_processing"]
    assert pp["summaries"] == {"status": "failed", "reason": "unexpected error: RuntimeError: oops"}
    assert pp["comparison"] == {"status": "failed", "reason": "summaries were not made"}


def test_a_failure_with_an_empty_message_never_writes_an_empty_reason(tmp_path, capsys, monkeypatch):
    from griplab.core.states import GripLabError

    _fail_summaries(monkeypatch, GripLabError(Reason.INVALID_INPUT, "", "x"))
    _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "empty", capsys)
    pp = _report_of(tmp_path, "empty")["post_processing"]
    assert pp["summaries"]["status"] == "failed" and pp["summaries"]["reason"].strip()


def test_an_unexpected_comparison_bug_never_loses_the_run_or_the_bundle(tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline

    def bug(summaries):
        raise RuntimeError("oops")

    monkeypatch.setattr(pipeline, "compare_candidates", bug)
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "cmpbug", capsys)
    assert code == 7
    assert lines[0] == POST_HEAD + "comparison not made [synthetic_fixture]"
    assert "note: comparison not made: unexpected error: RuntimeError: oops" in lines
    assert not any(ln.startswith("comparison:") for ln in lines)
    report = _report_of(tmp_path, "cmpbug")
    assert report["comparison"] is None and report["summaries"]  # the summaries are kept
    assert report["post_processing"]["summaries"] == {"status": "ok", "reason": None}
    assert report["post_processing"]["comparison"] == {
        "status": "failed", "reason": "unexpected error: RuntimeError: oops"}


def test_empty_summaries_with_candidates_are_a_failure_not_ok(tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline

    monkeypatch.setattr(pipeline, "summarise_run", lambda run: [])  # returns, never raises
    code, lines = _run_cli(tmp_path, planar_sweep_raw(hardware=SYN_HW), "emptysum", capsys)
    assert code == 7
    assert lines[0] == POST_HEAD + "summaries not made, comparison not made [synthetic_fixture]"
    pp = _report_of(tmp_path, "emptysum")["post_processing"]
    assert pp["summaries"] == {"status": "failed", "reason": "no summaries produced"}
    assert pp["comparison"] == {"status": "failed", "reason": "summaries were not made"}


def test_post_processing_failures_are_recorded_on_the_run_result(monkeypatch):
    _refuse_comparison(monkeypatch, "boom")
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert run.post_processing == {"comparison": "boom"}


def test_a_clean_run_records_no_post_processing_failure():
    run = run_pipeline(parse_case(planar_sweep_raw(hardware=SYN_HW)), PlanarFinger())
    assert run.post_processing == {}
