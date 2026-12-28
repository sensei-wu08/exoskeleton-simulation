"""The CLI head line when no candidate is feasible, and report.json's ``feasible_candidates``.

Infeasible is a valid answer (exit code 0), but a first line reading ``OK:`` over a run where
nothing can do the job misleads. Single-pose runs judge each candidate's own result; multi-pose
runs judge its summary (feasible across the whole motion), so one feasible pose is not enough.
"""
import copy
import dataclasses
import json
from pathlib import Path

import pytest

from griplab import cli
from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.states import Check, Feasibility, GripLabError, Outcome, Reason
from griplab.pipeline import per_pose_rows, run_pipeline
from fixtures.helpers import cache_git_identity, run_cli_analytic  # noqa: F401
from fixtures.planar import make_endpoints_coincident, planar_sweep_raw, raw_analytic

pytestmark = pytest.mark.usefixtures("cache_git_identity")

NO_FEASIBLE = "COMPLETED, NO FEASIBLE CANDIDATE:"
# Generous ratings: every pose and the whole motion are feasible.
GOOD_HW = {"id": "synthetic-actuator-v0", "max_push": 1e9, "max_pull": 1e9, "force_unit": "N",
           "min_length": 0, "max_length": 1000, "stroke": 1000, "length_unit": "mm",
           "speed": None, "source": "synthetic_test_only"}
INF, UNA, NA, FEAS = (Feasibility.INFEASIBLE, Feasibility.UNASSESSED,
                      Feasibility.NOT_APPLICABLE, Feasibility.FEASIBLE)


def _hw(**changes):
    return {**GOOD_HW, **changes}


def _run(tmp_path, raw, name, capsys):
    code, lines = run_cli_analytic(tmp_path, raw, name, capsys)
    (bundle,) = [p for p in (tmp_path / f"out-{name}").iterdir() if not p.name.startswith(".")]
    return code, lines, json.loads((bundle / "report.json").read_text(encoding="utf-8"))


def _single(**hardware_changes):
    raw = raw_analytic()
    raw["hardware"] = {**raw["hardware"], **hardware_changes}
    return raw


def _two_candidates(raw):
    raw = copy.deepcopy(raw)
    second = copy.deepcopy(raw["candidates"][0])
    second["id"] = "planar-2"
    raw["candidates"].append(second)
    return raw


def _head_with(run, feasibilities):
    run.summaries = [dataclasses.replace(s, feasibility=f) for s, f in zip(run.summaries, feasibilities)]
    return cli._summary_lines(run, per_pose_rows(run, "h"))[0]


# ------------------------------------------------------------------ single pose


def test_single_pose_infeasible_candidate_gets_the_no_feasible_head(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, _single(max_push=1, max_pull=1), "inf1", capsys)
    assert code == 0
    assert lines[0] == f"{NO_FEASIBLE} 1 pose(s) run, 1 infeasible, 0 unassessed [synthetic_fixture]"
    assert not any(ln.startswith("OK:") for ln in lines)
    assert rep["feasible_candidates"] == []


def test_single_pose_feasible_candidate_keeps_ok(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, raw_analytic(), "ok1", capsys)
    assert code == 0 and lines[0] == "OK: 1 pose(s) run [synthetic_fixture]"
    assert rep["feasible_candidates"] == ["planar-1"]


def test_single_pose_unassessed_candidate_is_counted_as_unassessed(tmp_path, capsys):
    raw = raw_analytic()
    raw["hardware"] = None
    code, lines, rep = _run(tmp_path, raw, "una1", capsys)
    assert code == 0
    assert lines[0] == f"{NO_FEASIBLE} 1 pose(s) run, 0 infeasible, 1 unassessed [synthetic_fixture]"
    assert rep["feasible_candidates"] == []


# ------------------------------------------------------------------ sweeps


def test_sweep_where_every_summary_is_infeasible(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, planar_sweep_raw(hardware=_hw(max_push=1, max_pull=1)), "inf20", capsys)
    assert code == 0
    assert lines[0] == f"{NO_FEASIBLE} 20 pose(s) run, 1 infeasible, 0 unassessed [synthetic_fixture]"
    assert not any(ln.startswith("OK:") for ln in lines)
    assert rep["feasible_candidates"] == []


def test_sweep_where_every_summary_is_unassessed(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, planar_sweep_raw(hardware=None), "una20", capsys)
    assert code == 0
    assert lines[0] == f"{NO_FEASIBLE} 20 pose(s) run, 0 infeasible, 1 unassessed [synthetic_fixture]"
    assert rep["feasible_candidates"] == []


def test_sweep_with_a_feasible_summary_keeps_ok(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, planar_sweep_raw(hardware=GOOD_HW), "ok20", capsys)
    assert code == 0 and lines[0].startswith("OK: 20 pose(s) run")
    assert rep["feasible_candidates"] == ["planar-1"]


def test_a_sweep_judges_the_summary_not_the_individual_poses(tmp_path, capsys):
    # every pose is within the force limits, but the motion needs more stroke than the rating
    raw = planar_sweep_raw(hardware=_hw(stroke=1))
    run = run_pipeline(parse_case(raw), PlanarFinger())
    assert all(c.feasibility is FEAS for p in run.poses for c in p.candidates)
    assert run.summaries[0].feasibility is INF
    code, lines, rep = _run(tmp_path, raw, "stroke", capsys)
    assert code == 0
    assert lines[0] == f"{NO_FEASIBLE} 20 pose(s) run, 1 infeasible, 0 unassessed [synthetic_fixture]"
    assert rep["feasible_candidates"] == []


def test_counts_come_from_the_summaries_and_not_applicable_counts_as_neither():
    run = run_pipeline(parse_case(_two_candidates(planar_sweep_raw(hardware=GOOD_HW))), PlanarFinger())
    assert len(run.summaries) == 2
    tail = " pose(s) run, {} infeasible, {} unassessed [synthetic_fixture]"
    assert _head_with(run, (INF, UNA)) == NO_FEASIBLE + " 20" + tail.format(1, 1)
    assert _head_with(run, (INF, INF)) == NO_FEASIBLE + " 20" + tail.format(2, 0)
    assert _head_with(run, (INF, NA)) == NO_FEASIBLE + " 20" + tail.format(1, 0).replace(
        " [", ", 1 not applicable [")
    assert _head_with(run, (FEAS, INF)).startswith("OK:")
    assert _head_with(run, (NA, FEAS)).startswith("OK:")


def test_not_applicable_is_never_feasible_so_the_head_is_never_ok():
    # an empty feasible_candidates with candidates present must never sit under "OK:"
    run = run_pipeline(parse_case(_two_candidates(planar_sweep_raw(hardware=GOOD_HW))), PlanarFinger())
    head = _head_with(run, (NA, NA))
    assert head == NO_FEASIBLE + " 20 pose(s) run, 0 infeasible, 0 unassessed, 2 not applicable [synthetic_fixture]"


def test_the_head_and_feasible_candidates_cannot_disagree():
    from griplab.report import feasible_candidates

    run = run_pipeline(parse_case(_two_candidates(planar_sweep_raw(hardware=GOOD_HW))), PlanarFinger())
    for combo in [(FEAS, FEAS), (FEAS, INF), (INF, UNA), (NA, NA), (NA, FEAS), (UNA, UNA)]:
        head = _head_with(run, combo)
        listed, _ = feasible_candidates(run)
        assert head.startswith("OK:") == bool(listed), combo
    # no candidates: OK, and an empty list
    run.case = parse_case({**planar_sweep_raw(hardware=GOOD_HW), "candidates": []})
    assert feasible_candidates(run) == ([], None)


def test_coupled_all_feasible_or_not_applicable_is_not_ok_when_the_list_is_empty():
    from griplab.report import feasible_candidates
    from test_coupled_pipeline import two_poses

    run = run_pipeline(parse_case(_coupled(poses=two_poses())), PlanarFinger())
    run.poses[0].coupled = dataclasses.replace(run.poses[0].coupled, feasibility=FEAS)
    run.poses[1].coupled = dataclasses.replace(run.poses[1].coupled, feasibility=NA)
    assert feasible_candidates(run) == ([], None)
    head = cli._summary_lines(run, per_pose_rows(run, "h"))[0]
    assert head == COUPLED_NO_FEASIBLE.format(n=2, k=0, j=1) + " [synthetic_fixture]"


def test_the_no_feasible_head_carries_the_unknown_output_count_when_nonzero(tmp_path, capsys):
    raw = raw_analytic()
    raw["load"] = None
    _, lines, _ = _run(tmp_path, raw, "unk", capsys)
    assert lines[0] == (f"{NO_FEASIBLE} 1 pose(s) run, 0 infeasible, 1 unassessed,"
                        " 6 output(s) unknown [synthetic_fixture]")


# ------------------------------------------------------------------ load-only


def test_load_only_run_keeps_ok(tmp_path, capsys):
    raw = raw_analytic()
    raw["candidates"] = []
    code, lines, rep = _run(tmp_path, raw, "loadonly", capsys)
    assert code == 0 and lines[0].startswith("OK:")
    assert rep["feasible_candidates"] == []


# ------------------------------------------------------------------ precedence


def test_partial_wins_over_no_feasible(tmp_path, capsys):
    raw = _single(max_push=1, max_pull=1)
    raw["poses"].append({"id": "bad", "unit": "deg", "time_s": None,
                         "values": {"MCP2_flex": 0, "PIP_flex": 0}})  # lacks DIP: this pose fails
    code, lines, rep = _run(tmp_path, raw, "partial", capsys)
    assert code == 5 and lines[0] == "PARTIAL: 1 of 2 poses failed"
    assert not any("NO FEASIBLE" in ln for ln in lines)
    assert rep["feasible_candidates"] == []


def test_candidate_errors_win_over_no_feasible(tmp_path, capsys):
    raw = _single(max_push=1, max_pull=1)
    make_endpoints_coincident(raw)
    code, lines, _ = _run(tmp_path, raw, "caderr", capsys)
    assert code == 0 and lines[0].startswith("COMPLETED WITH CANDIDATE ERRORS:")
    assert not any("NO FEASIBLE" in ln for ln in lines)


def test_post_processing_errors_win_over_no_feasible(tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline

    def refuse(summaries):
        raise GripLabError(Reason.INVALID_INPUT, "boom", "summaries")

    monkeypatch.setattr(pipeline, "compare_candidates", refuse)
    code, lines, _ = _run(tmp_path, planar_sweep_raw(hardware=None), "post", capsys)
    assert code == 7 and lines[0].startswith("COMPLETED WITH POST-PROCESSING ERRORS:")
    assert not any("NO FEASIBLE" in ln for ln in lines)


def test_reference_mismatch_wins_over_no_feasible():
    run = run_pipeline(parse_case(_single(max_push=1, max_pull=1)), PlanarFinger())
    run.poses[0].reference_check = Check("reference_regression", Outcome.FAIL, 1.0, 1e-9, "N·m")
    lines = cli._summary_lines(run, per_pose_rows(run, "h"))
    assert lines[0].startswith("REFERENCE MISMATCH:")
    assert lines[1].startswith("COMPLETED WITH REFERENCE MISMATCH:")
    assert "NO FEASIBLE" not in lines[1]


# ------------------------------------------------------------------ report field


def test_feasible_candidates_lists_ids_in_case_order(tmp_path, capsys):
    raw = _two_candidates(planar_sweep_raw(hardware=GOOD_HW))
    _, _, rep = _run(tmp_path, raw, "two", capsys)
    assert rep["feasible_candidates"] == ["planar-1", "planar-2"]
    assert rep["feasible_candidates_reason"] is None


def test_feasible_candidates_is_null_with_a_reason_when_the_summaries_were_not_made(
        tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline

    def boom(*args, **kwargs):
        raise RuntimeError("oops")

    monkeypatch.setattr(pipeline, "summarise_run", boom)
    code, _, rep = _run(tmp_path, planar_sweep_raw(hardware=GOOD_HW), "unknown", capsys)
    assert code == 7
    assert rep["feasible_candidates"] is None
    assert "summaries not made" in rep["feasible_candidates_reason"]
    assert "oops" in rep["feasible_candidates_reason"]


# ------------------------------------------------------------------ coupled runs
# A coupled set is feasible only if its coupled result is feasible at every pose, so the set
# works across the whole motion. The candidates are one set, never alternatives.

COUPLED_NO_FEASIBLE = NO_FEASIBLE + " {n} pose(s) run, coupled set infeasible at {k} pose(s), unassessed at {j}"


def _coupled(**kw):
    from test_coupled_pipeline import coupled_raw

    return coupled_raw(**kw)


def _tight(candidates=None, **kw):
    from test_coupled_pipeline import C_BOTH, C_PIP, C_WIDE

    raw = _coupled(candidates=candidates or [C_PIP, C_BOTH, C_WIDE], **kw)
    raw["hardware"] = {**raw["hardware"], "max_push": 1, "max_pull": 1}
    return raw


def test_coupled_exact_feasible_case_keeps_ok_and_lists_every_actuator(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, _coupled(), "cexact", capsys)
    assert code == 0
    assert lines[0] == "OK: 1 pose(s) run [synthetic_fixture]"
    assert rep["feasible_candidates"] == ["c-pip", "c-both"]
    assert rep["feasible_candidates_reason"] is None


def test_coupled_approximate_over_rating_case_is_no_feasible(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, _tight(), "capprox", capsys)
    assert code == 0
    assert lines[0] == COUPLED_NO_FEASIBLE.format(n=1, k=1, j=0) + " [synthetic_fixture]"
    assert not any(ln.startswith("OK:") for ln in lines)
    assert any(ln.startswith("coupled ref: approximate") for ln in lines)
    assert rep["feasible_candidates"] == []


def test_a_coupled_sweep_within_its_ratings_gets_the_ok_head(tmp_path, capsys):
    from test_coupled_pipeline import two_poses

    code, lines, rep = _run(tmp_path, _coupled(poses=two_poses()), "csweep", capsys)
    assert code == 0
    assert lines[0] == "OK: 2 pose(s) run [synthetic_fixture]"
    assert rep["feasible_candidates"] == ["c-pip", "c-both"]


def test_a_coupled_sweep_over_its_stroke_gets_the_no_feasible_head(tmp_path, capsys):
    from test_coupled_pipeline import two_poses

    raw = _coupled(poses=two_poses())
    raw["hardware"] = {**raw["hardware"], "stroke": 0.1}
    code, lines, rep = _run(tmp_path, raw, "cstroke", capsys)
    assert code == 0
    assert lines[0] == COUPLED_NO_FEASIBLE.format(n=2, k=2, j=0) + " [synthetic_fixture]"
    assert rep["feasible_candidates"] == []
    coupled = [x for x in lines if x.startswith("coupled ")]
    assert len(coupled) == 2 and all("stroke_exceeded" in x for x in coupled)


def test_coupled_sweep_of_approximate_poses_counts_them_as_infeasible(tmp_path, capsys):
    from test_coupled_pipeline import two_poses

    code, lines, _ = _run(tmp_path, _tight(poses=two_poses()), "cmixed", capsys)
    assert code == 0
    assert lines[0].startswith(COUPLED_NO_FEASIBLE.format(n=2, k=2, j=0))


def test_coupled_set_is_feasible_only_if_every_pose_is():
    from griplab.report import candidate_feasibility
    from test_coupled_pipeline import two_poses

    run = run_pipeline(parse_case(_coupled(poses=two_poses())), PlanarFinger())
    assert candidate_feasibility(run)[0] == {"c-pip": FEAS, "c-both": FEAS}
    assert cli._summary_lines(run, per_pose_rows(run, "h"))[0].startswith("OK:")
    run.poses[1].coupled = dataclasses.replace(run.poses[1].coupled, feasibility=INF)
    assert all(f is not FEAS for f in candidate_feasibility(run)[0].values())
    assert cli._summary_lines(run, per_pose_rows(run, "h"))[0].startswith(
        COUPLED_NO_FEASIBLE.format(n=2, k=1, j=0))


def test_coupled_precedence_candidate_errors_win_over_no_feasible(tmp_path, capsys):
    from test_coupled_pipeline import C_COINCIDENT, C_PIP

    bad = C_COINCIDENT
    code, lines, rep = _run(tmp_path, _coupled(candidates=[C_PIP, bad]), "cerr", capsys)
    assert code == 0 and lines[0].startswith("COMPLETED WITH CANDIDATE ERRORS:")
    assert rep["feasible_candidates"] == []


def test_coupled_run_without_candidates_keeps_ok(tmp_path, capsys):
    code, lines, rep = _run(tmp_path, _coupled(candidates=[]), "cnone", capsys)
    assert code == 0 and lines[0].startswith("OK:")
    assert rep["feasible_candidates"] == []


@pytest.mark.opensim
def test_real_model_coupled_case_is_ok_and_lists_the_three_seeds(tmp_path, capsys, model_path):
    case = Path(__file__).resolve().parent.parent / "cases" / "first_case_coupled_synthetic.json"
    out = tmp_path / "out"
    code = cli.main(["run", str(case), "--out", str(out), "--model", str(model_path)])
    lines = capsys.readouterr().out.splitlines()
    (bundle,) = [p for p in out.iterdir() if not p.name.startswith(".")]
    rep = json.loads((bundle / "report.json").read_text(encoding="utf-8"))
    assert code == 0 and lines[0].startswith("OK: 1 pose(s) run")
    assert rep["feasible_candidates"] == ["mcp-dorsal", "pip-dorsal", "dip-dorsal"]
