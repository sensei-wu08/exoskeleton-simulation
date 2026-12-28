"""The coupled solver inside the pipeline, the report, the CSVs and the CLI (G9.6).

The analytic planar finger runs everywhere; the real-model test is marked ``opensim``.
Geometry used below (planar finger at MCP 0, PIP 30, DIP 20 deg, probed once):
``c-pip`` acts on PIP only (R about -0.0040), ``c-both`` on PIP and DIP (about -0.0031 and
-0.0091), ``c-wide`` on PIP and DIP too, and ``c-mcp`` on MCP only (no leverage on a target).
"""
import copy
import csv
import json
import os
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from fixtures.helpers import BoomFinger, ComputedFinger, SkewedJacobianFinger, cache_git_identity  # noqa: F401
from fixtures.planar import COINCIDENT_A_LOCAL, COINCIDENT_B_LOCAL, raw_analytic
from fixtures.seeds import DIP_DORSAL, MCP_DORSAL, PIP_DORSAL, SYN
from griplab import cli
from griplab.core.analytic import PlanarFinger
from griplab.core.case import load_case, parse_case
from griplab.core.states import Execution, Feasibility, Outcome, Reason, Source
from griplab.pipeline import coupled_reasons, per_pose_rows, run_pipeline
from griplab.core.sweep import series_rows
from griplab.report import PER_POSE_COLUMNS, build_report, input_sha256

REPO = Path(__file__).resolve().parent.parent
POSE = {"MCP2_flex": 0, "PIP_flex": 30, "DIP_flex": 20}
TARGETS = ["PIP_flex", "DIP_flex"]
COUPLED_REASON = "coupled solver: candidates are solved together, not compared"

pytestmark = pytest.mark.usefixtures("cache_git_identity")


def cand(cid, a_body, a_pt, b_body, b_pt, direction="both"):
    return {"id": cid, "a": {"body": a_body, "point_local": list(a_pt), "unit": "m"},
            "b": {"body": b_body, "point_local": list(b_pt), "unit": "m"},
            "allowed_direction": direction, "source": "synthetic_fixture"}


C_PIP = cand("c-pip", "Iphalanx1", (0.030, -0.012, 0.0), "Iphalanx2", (0.010, 0.008, 0.0))
C_BOTH = cand("c-both", "Iphalanx1", (0.030, -0.010, 0.0), "Iphalanx3", (0.010, 0.008, 0.0))
C_WIDE = cand("c-wide", "Iphalanx1", (0.035, -0.010, 0.0), "Iphalanx3", (0.020, -0.006, 0.0))
C_MCP = cand("c-mcp", "metacarpal2", (0.02, 0.01, 0.0), "Iphalanx1", (0.005, -0.012, 0.0))
# Both ends at the PIP joint: L = 0, so the direction is undefined (COINCIDENT_ENDPOINTS), a
# per-candidate error found at the pose.
C_COINCIDENT = cand("coincident", "Iphalanx1", COINCIDENT_A_LOCAL, "Iphalanx2", COINCIDENT_B_LOCAL)


def coupled_raw(candidates=None, poses=None, **scope) -> dict:
    raw = raw_analytic()
    raw["poses"] = poses or [{"id": "ref", "unit": "deg", "time_s": None, "values": dict(POSE)}]
    raw["scope"].update(
        {"target_coordinates": list(TARGETS), "solver": "coupled",
         "human_contribution_Nm": {"PIP_flex": 0.0, "DIP_flex": 0.0}, **scope}
    )
    raw["candidates"] = copy.deepcopy(candidates if candidates is not None else [C_PIP, C_BOTH])
    return raw


def coupled_analytic_case(**kw):
    return parse_case(coupled_raw(**kw))


def two_poses():
    return [
        {"id": "ref", "unit": "deg", "time_s": None, "values": dict(POSE)},
        {"id": "p2", "unit": "deg", "time_s": None, "values": {**POSE, "PIP_flex": 35}},
    ]


def run_of(raw, backend=None):
    return run_pipeline(parse_case(raw), backend or PlanarFinger())


def coupled_of(run, pose=0):
    return run.poses[pose].coupled


# ------------------------------------------------------------------ the planar coupled pipeline end to end


def test_pipeline_coupled_planar():  # G9.6
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    assert run.execution is Execution.COMPLETED
    s = coupled_of(run)
    assert s.status == "exact" and s.objective == "min_total_force_L1"
    assert s.coordinate_order == ("PIP_flex", "DIP_flex") and s.actuator_ids == ("c-pip", "c-both")
    R = np.array(s.matrix_m_per_rad)
    assert R.shape == (2, 2) and s.rank == 2
    tau = np.array(run.poses[0].demand.assistance_Nm)
    f = np.array(s.forces_N)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9
    assert f == pytest.approx(np.linalg.solve(R, tau), rel=1e-6)
    assert s.diagnostics == () and s.feasibility is Feasibility.FEASIBLE
    assert max(abs(r) for r in s.residual_Nm) <= 1e-9


@pytest.mark.parametrize("broken", [None, types.ModuleType("scipy.optimize")], ids=["missing", "damaged"])
def test_a_coupled_run_without_a_working_scipy_fails_instead_of_reporting_unsolved_poses(monkeypatch, broken):
    monkeypatch.setitem(sys.modules, "scipy.optimize", broken)  # None: importing it raises
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    assert run.execution is Execution.FAILED and run.poses == []
    assert any("scipy.optimize" in line for line in run.logs)


def test_coupled_matrix_rows_follow_the_target_order_not_the_backend_order():
    run = run_pipeline(coupled_analytic_case(**{"target_coordinates": ["DIP_flex", "PIP_flex"],
                                                "human_contribution_Nm": {"PIP_flex": 0.0, "DIP_flex": 0.0}}),
                       PlanarFinger())
    s = coupled_of(run)
    assert s.coordinate_order == ("DIP_flex", "PIP_flex")
    d = run.poses[0].demand
    assert d.target_coordinates == ("DIP_flex", "PIP_flex")
    R, tau, f = np.array(s.matrix_m_per_rad), np.array(d.assistance_Nm), np.array(s.forces_N)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9
    # the DIP row: c-pip has no leverage on DIP, c-both has
    # finite-difference leverage: zero up to ~1e-13 noise that varies with the NumPy build
    assert R[0, 0] == pytest.approx(0.0, abs=1e-9) and abs(R[0, 1]) > 1e-3


# ------------------------------------------------------------------ candidate rows: the verdict lives in the pose's coupled block


def test_candidates_keep_their_geometry_but_get_no_solution_or_verdict_of_their_own():
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    cands = run.poses[0].candidates
    assert [c.candidate_id for c in cands] == ["c-pip", "c-both"]
    for cr in cands:
        assert cr.geometry is not None and cr.solution is None and cr.error is None
        assert cr.feasibility is Feasibility.NOT_APPLICABLE
        assert cr.message == "solved as a coupled set; see coupled"
        assert "solved as a coupled set; see coupled" in cr.verdict
        assert cr.verdict.startswith("not_applicable")
        assert cr.source is Source.SYNTHETIC_FIXTURE and cr.checks == []


def test_a_candidate_error_is_kept_per_candidate():
    bad = C_COINCIDENT
    run = run_of(coupled_raw([C_PIP, bad]))
    good, errored = run.poses[0].candidates
    assert good.geometry is not None and good.error is None
    assert errored.error is Reason.COINCIDENT_ENDPOINTS and errored.solution is None
    # a healthy candidate's verdict lives in `coupled`; an errored one is
    # UNASSESSED, as in the single path, with its error in the verdict
    assert good.feasibility is Feasibility.NOT_APPLICABLE
    assert errored.feasibility is Feasibility.UNASSESSED and "coincident_endpoints" in errored.verdict
    assert errored.verdict.startswith("unassessed [coincident_endpoints]")


# ------------------------------------------------------------------ failed geometry: the set is not solved on the survivors


def test_failed_geometry_blocks_the_whole_set_and_names_the_actuator():
    bad = C_COINCIDENT
    run = run_of(coupled_raw([C_PIP, bad]))
    s = coupled_of(run)
    assert s.status == "unassessed" and s.forces_N == (None, None)
    assert s.diagnostics[0] is Reason.COINCIDENT_ENDPOINTS
    assert "coincident" in s.message and "c-pip" not in s.message.split("failed")[0]
    assert s.feasibility is Feasibility.UNASSESSED
    assert s.actuator_ids == ("c-pip", "coincident")
    # not solved on the survivors: no force is invented for c-pip
    assert all(f is None for f in s.forces_N)


# ------------------------------------------------------------------ degenerate shapes: zero leverage is judged per actuator and per row


def test_zero_candidates_gives_no_coupled_result_and_a_log_line():
    run = run_of(coupled_raw([]))
    assert run.execution is Execution.COMPLETED
    assert coupled_of(run) is None and run.poses[0].candidates == []
    assert any("coupled" in line and "no candidates" in line for line in run.logs)


def test_unknown_load_is_unassessed_with_the_real_cause_first():
    raw = coupled_raw()
    raw["load"] = None
    s = coupled_of(run_of(raw))
    assert s.status == "unassessed" and s.diagnostics[0] is Reason.LOAD_UNKNOWN
    assert Reason.ASSISTANCE_UNRESOLVED in s.diagnostics
    assert s.forces_N == (None, None) and s.residual_Nm == (None, None)
    assert s.support_torque_Nm and all(v is None for v in s.support_torque_Nm.values())
    assert s.feasibility is Feasibility.UNASSESSED
    by = {c.name: c for c in s.checks}
    assert by["force_limit:c-pip"].reason is Reason.LOAD_UNKNOWN


def test_unresolved_human_contribution_is_unassessed_with_its_own_reason():
    s = coupled_of(run_of(coupled_raw(human_contribution_Nm={"PIP_flex": 0.0, "DIP_flex": None})))
    assert s.status == "unassessed" and s.diagnostics[0] is Reason.ASSISTANCE_UNRESOLVED
    assert s.forces_N == (None, None)


def test_a_target_no_actuator_reaches_is_zero_leverage_and_still_solved_approximately():
    raw = coupled_raw([C_PIP, C_BOTH], target_coordinates=["MCP2_flex", "PIP_flex", "DIP_flex"],
                      human_contribution_Nm={"MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0})
    run = run_of(raw)
    s = coupled_of(run)
    assert Reason.ZERO_LEVERAGE in s.diagnostics and Reason.RANK_DEFICIENT in s.diagnostics
    assert s.status == "approximate" and s.feasibility is Feasibility.INFEASIBLE
    mcp_tau = run.poses[0].demand.assistance_Nm[0]
    # The residual uses the true (finite-difference) R, whose MCP entries are noise of ~1e-13
    # m/rad for actuators that do not span MCP; that noise moves with the NumPy build (CI saw
    # 1.35e-12 N·m on numpy 2.5). 1e-9 is the transmission noise floor used by sibling tests.
    assert s.residual_Nm[0] == pytest.approx(mcp_tau, abs=1e-9) and abs(mcp_tau) > 1e-3


def test_a_dead_target_row_keeps_zero_leverage_in_the_csv_reason_even_when_exact():
    three = {"target_coordinates": ["MCP2_flex", "PIP_flex", "DIP_flex"]}
    hold = run_of(coupled_raw(**three, human_contribution_Nm={
        "MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0})).poses[0].demand.holding_Nm
    # the human takes the whole MCP demand, so nothing is asked of the row nobody reaches
    run = run_of(coupled_raw(**three, human_contribution_Nm={
        "MCP2_flex": hold[0], "PIP_flex": 0.0, "DIP_flex": 0.0}))
    s = coupled_of(run)
    assert s.status == "exact" and Reason.ZERO_LEVERAGE in s.diagnostics
    forces = [r for r in rows_of(run) if r["output"] == "coupled_force"]
    assert forces and all("zero_leverage" in r["reason"] for r in forces)
    assert "zero_leverage" in cli._coupled_line("ref", s)


def test_unassigned_demand_with_a_human_contribution_and_a_partial_assist_fraction():
    human = {"PIP_flex": 0.01, "DIP_flex": 0.002}
    run = run_pipeline(coupled_analytic_case(assist_fraction=0.25, human_contribution_Nm=human),
                       PlanarFinger())
    d, s = run.poses[0].demand, coupled_of(run)
    hold = dict(zip(d.coordinate_order, d.holding_Nm))
    for coord in TARGETS:
        want = (1 - 0.25) * (hold[coord] - human[coord])
        # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
        assert s.unassigned_demand_Nm[coord] == pytest.approx(want, abs=1e-9)
        assert want > 0.001  # a real, non-trivial number
    # the assisted part is the other quarter, and the actuators deliver exactly that
    tau = np.array([0.25 * (hold[c] - human[c]) for c in TARGETS])
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert np.array(d.assistance_Nm) == pytest.approx(tau, abs=1e-9)
    R, f = np.array(s.matrix_m_per_rad), np.array(s.forces_N)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9


# ------------------------------------------------------------------ the wide, bounded case


def test_wide_over_actuated_case_with_tight_bounds_is_approximate_with_residuals():
    tight = {**raw_analytic()["hardware"], "max_push": 1, "max_pull": 1}
    raw = coupled_raw([C_PIP, C_BOTH, C_WIDE])
    raw["hardware"] = tight
    run = run_of(raw)
    s = coupled_of(run)
    assert s.status == "approximate" and s.objective == "bounded_least_squares"
    assert Reason.OVER_ACTUATED in s.diagnostics and Reason.APPROXIMATE_ONLY in s.diagnostics
    assert s.feasibility is Feasibility.INFEASIBLE
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert all(abs(f) <= 1.0 + 1e-9 for f in s.forces_N)
    assert max(abs(r) for r in s.residual_Nm) > 1e-3
    by = {c.name: c for c in s.checks}
    assert by["residual:PIP_flex"].outcome is Outcome.FAIL or by["residual:DIP_flex"].outcome is Outcome.FAIL
    # every residual is in the CSV rows and the report, none hidden
    rows = per_pose_rows(run, input_sha256(run.case.raw))
    shown = {r["output"]: r for r in rows if r["output"].startswith("coupled_residual_torque")}
    assert set(shown) == {"coupled_residual_torque:PIP_flex", "coupled_residual_torque:DIP_flex"}
    assert all(r["value"] is not None and r["status"] != "ok" for r in shown.values()
               if abs(r["value"]) > 1e-6)


def test_the_same_wide_case_with_ample_ratings_is_exact():
    run = run_of(coupled_raw([C_PIP, C_BOTH, C_WIDE]))
    s = coupled_of(run)
    assert s.status == "exact" and Reason.OVER_ACTUATED in s.diagnostics
    assert Reason.NON_UNIQUE in s.diagnostics  # rank 2 < 3 actuators
    R, f = np.array(s.matrix_m_per_rad), np.array(s.forces_N)
    assert np.max(np.abs(R @ f - np.array(run.poses[0].demand.assistance_Nm))) <= 1e-9


# ------------------------------------------------------------------ warnings with several targets


def test_per_candidate_zero_leverage_warnings_are_dropped_when_the_actuator_acts_on_a_target():
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    for cr in run.poses[0].candidates:
        assert Reason.ZERO_LEVERAGE not in [w[0] for w in cr.geometry.warnings]


def test_an_actuator_with_no_leverage_on_any_target_keeps_its_alarm():
    run = run_of(coupled_raw([C_PIP, C_BOTH, C_MCP]))
    by = {c.candidate_id: c for c in run.poses[0].candidates}
    assert Reason.ZERO_LEVERAGE in [w[0] for w in by["c-mcp"].geometry.warnings]
    assert Reason.ZERO_LEVERAGE not in [w[0] for w in by["c-pip"].geometry.warnings]


def test_single_joint_runs_keep_their_zero_leverage_warnings():
    raw = raw_analytic()  # solver single, one target (PIP)
    raw["poses"][0]["values"] = dict(POSE)
    raw["candidates"] = [copy.deepcopy(C_MCP)]  # acts on MCP only: no leverage on the target
    cr = run_pipeline(parse_case(raw), PlanarFinger()).poses[0].candidates[0]
    assert Reason.ZERO_LEVERAGE in [w[0] for w in cr.geometry.warnings]


# ------------------------------------------------------------------ source labels: the weakest of the mounts and the hardware


def test_coupled_source_is_the_weakest_of_the_mounts_and_the_hardware():
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    assert coupled_of(run).source is Source.SYNTHETIC_FIXTURE
    # a computed backend with synthetic mounts: still synthetic
    run = run_pipeline(coupled_analytic_case(), ComputedFinger())
    assert coupled_of(run).source is Source.SYNTHETIC_FIXTURE
    # computed mounts with synthetic hardware: synthetic (the ratings are invented)
    raw = coupled_raw()
    for c in raw["candidates"]:
        c["source"] = "computed"
    run = run_of(raw, ComputedFinger())
    assert coupled_of(run).source is Source.SYNTHETIC_FIXTURE
    # computed mounts with real (non-synthetic) hardware: computed
    raw["hardware"]["source"] = "vendor datasheet"
    run = run_of(raw, ComputedFinger())
    assert coupled_of(run).source is Source.COMPUTED
    # one synthetic mount among computed ones weakens the set
    raw["candidates"][0]["source"] = "synthetic_fixture"
    run = run_of(raw, ComputedFinger())
    assert coupled_of(run).source is Source.SYNTHETIC_FIXTURE


def test_an_unassessed_coupled_result_still_carries_a_source():
    bad = C_COINCIDENT
    s = coupled_of(run_of(coupled_raw([C_PIP, bad])))
    assert s.source is Source.SYNTHETIC_FIXTURE


# ------------------------------------------------------------------ motion checks: each actuator's stroke and speed over the whole sweep, on every pose


def by_name(sol):
    return {c.name: c for c in sol.checks}


def lengths_of(run, cid):
    return [next(c for c in p.candidates if c.candidate_id == cid).geometry.length_m for p in run.poses]


def test_a_coupled_sweep_within_stroke_is_feasible_at_every_pose():
    run = run_of(coupled_raw(poses=two_poses()))
    assert len(run.poses) == 2
    for pose in run.poses:
        s = pose.coupled
        assert s.status == "exact" and s.feasibility is Feasibility.FEASIBLE
        by = by_name(s)
        for cid in ("c-pip", "c-both"):
            L = lengths_of(run, cid)
            assert by[f"stroke:{cid}"].outcome is Outcome.PASS
            assert by[f"stroke:{cid}"].value == pytest.approx(max(L) - min(L), abs=1e-12)
        assert by["speed:c-pip"].outcome is Outcome.NOT_APPLICABLE
        assert by["speed:c-pip"].reason is Reason.NOT_TIMED


def test_a_coupled_sweep_over_its_stroke_rating_is_infeasible_at_every_pose_with_stroke_exceeded():
    raw = coupled_raw(poses=two_poses())
    # the spans are about 0.375 mm (c-pip) and 0.317 mm (c-both); 0.1 mm is below both and
    # still within max_length - min_length
    raw["hardware"] = {**raw["hardware"], "stroke": 0.1}
    run = run_of(raw)
    for pose in run.poses:
        assert pose.coupled.feasibility is Feasibility.INFEASIBLE
        assert Reason.STROKE_EXCEEDED in coupled_reasons(pose.coupled)
    rows = [r for r in per_pose_rows(run, "h") if r["output"] == "coupled_force"]
    assert rows and all("stroke_exceeded" in r["reason"] for r in rows)


def test_an_unknown_stroke_rating_leaves_a_coupled_sweep_unassessed():
    raw = coupled_raw(poses=two_poses())
    raw["hardware"] = {**raw["hardware"], "stroke": None}
    for pose in run_of(raw).poses:
        check = by_name(pose.coupled)["stroke:c-pip"]
        assert check.outcome is Outcome.UNASSESSED and check.reason is Reason.LIMIT_UNKNOWN
        assert pose.coupled.feasibility is Feasibility.UNASSESSED


def test_a_coupled_sweep_without_hardware_names_the_missing_field():
    raw = coupled_raw(poses=two_poses())
    raw["hardware"] = None  # the key is required; null is how a case has no hardware profile
    for pose in run_of(raw).poses:
        assert by_name(pose.coupled)["stroke:c-pip"].reason is Reason.MISSING_FIELD
        assert pose.coupled.feasibility is not Feasibility.FEASIBLE


def test_a_failed_pose_leaves_every_pose_s_stroke_check_unassessed():
    poses = two_poses() + [{"id": "p3", "unit": "deg", "time_s": None, "values": {**POSE, "PIP_flex": 40}}]
    poses[1]["values"]["PIP_flex"] = 200  # outside the PIP range: the pose fails
    run = run_of(coupled_raw(poses=poses))
    failed = run.poses[1]
    assert failed.error is Reason.INVALID_INPUT and failed.coupled is None
    survivors = [p for p in run.poses if p.error is None]
    assert [p.pose_id for p in survivors] == ["ref", "p3"]
    for pose in survivors:
        by = by_name(pose.coupled)
        for cid in ("c-pip", "c-both"):
            assert by[f"stroke:{cid}"].outcome is Outcome.UNASSESSED
            assert by[f"stroke:{cid}"].reason is failed.error
        assert pose.coupled.feasibility is not Feasibility.FEASIBLE


def test_a_set_whose_geometry_failed_still_gets_the_motion_checks():
    run = run_of(coupled_raw([C_PIP, C_COINCIDENT], poses=two_poses()))
    for pose in run.poses:
        by = by_name(pose.coupled)
        assert by["stroke:c-pip"].outcome is Outcome.PASS  # its lengths are known at every pose
        assert by["stroke:coincident"].outcome is Outcome.UNASSESSED
        assert by["stroke:coincident"].reason is Reason.COINCIDENT_ENDPOINTS
        assert pose.coupled.status == "unassessed"
        assert pose.coupled.feasibility is Feasibility.UNASSESSED


def test_a_timed_coordinated_coupled_path_over_its_speed_rating_is_infeasible():
    raw = coupled_raw()
    # the explicit base pose (PIP 30) lies outside the path (PIP 40..50), so the stroke over every
    # pose differs from the span of the path alone
    raw["pose_range"] = {"base": "ref", "mode": "coordinated", "samples": 3, "duration_s": 2,
                         "vary": {"PIP_flex": {"start": 40, "stop": 50, "unit": "deg"}}}
    raw["hardware"] = {**raw["hardware"], "speed": 0.01, "speed_unit": "mm/s"}
    run = run_of(raw)
    times = {p.id: p.time_s for p in run.case.poses}
    ids = [p.pose_id for p in run.poses]
    path = ["path-0001", "path-0002", "path-0003"]
    assert ids == ["ref", *path]
    for cid in ("c-pip", "c-both"):
        L = dict(zip(ids, lengths_of(run, cid)))
        want = max(abs(L[b] - L[a]) / (times[b] - times[a]) for a, b in zip(path, path[1:]))
        path_span = max(L[p] for p in path) - min(L[p] for p in path)
        for pose in run.poses:
            by = by_name(pose.coupled)
            speed = by[f"speed:{cid}"]
            assert speed.outcome is Outcome.FAIL and speed.reason is Reason.SPEED_EXCEEDED
            assert speed.value == pytest.approx(want, abs=1e-12)  # same arithmetic, same inputs
            stroke = by[f"stroke:{cid}"]
            assert stroke.value == pytest.approx(max(L.values()) - min(L.values()), abs=1e-12)
            assert abs(stroke.value - path_span) > 1e-6  # the base pose counts towards stroke
            assert pose.coupled.feasibility is Feasibility.INFEASIBLE


def test_a_stroke_pass_never_hides_a_per_pose_force_failure():
    raw = coupled_raw([C_PIP, C_BOTH], poses=two_poses())
    # the first pose needs 6.5 N on the PIP actuator, the second 5.1 N: a 6 N rating splits them
    raw["hardware"] = {**raw["hardware"], "max_push": 6.0, "max_pull": 6.0}
    run = run_of(raw)
    first, second = run.poses
    assert all(by_name(p.coupled)["stroke:c-pip"].outcome is Outcome.PASS for p in run.poses)
    assert first.coupled.feasibility is Feasibility.INFEASIBLE
    assert second.coupled.feasibility is Feasibility.FEASIBLE


def test_a_failure_in_the_motion_checks_keeps_the_run_and_no_pose_is_feasible(monkeypatch):
    import griplab.pipeline as pipeline

    def boom(run):
        raise ValueError("boom")

    monkeypatch.setattr(pipeline, "coupled_motion_checks", boom)
    run = run_of(coupled_raw(poses=two_poses()))
    assert run.execution is Execution.COMPLETED and len(run.poses) == 2
    for pose in run.poses:
        check = by_name(pose.coupled)["motion_checks"]
        assert check.outcome is Outcome.UNASSESSED and check.reason is Reason.INTERNAL_INCONSISTENCY
        assert "ValueError: boom" in check.message
        assert pose.coupled.feasibility is not Feasibility.FEASIBLE
    assert any("coupled motion checks not made: ValueError: boom" in line for line in run.logs)
    assert run.post_processing["motion_checks"] == "ValueError: boom"


def test_a_failure_while_attaching_the_motion_checks_takes_the_same_fallback(monkeypatch):
    import griplab.pipeline as pipeline

    real = pipeline.with_checks
    calls = []

    def flaky(sol, extra):
        calls.append(extra)
        if len(calls) == 1:  # the first attach fails; the fallback check is applied after it
            raise RuntimeError("attach failed")
        return real(sol, extra)

    monkeypatch.setattr(pipeline, "with_checks", flaky)
    run = run_of(coupled_raw(poses=two_poses()))
    assert run.execution is Execution.COMPLETED and len(run.poses) == 2
    for pose in run.poses:
        by = by_name(pose.coupled)
        assert by["motion_checks"].outcome is Outcome.UNASSESSED
        assert by["motion_checks"].reason is Reason.INTERNAL_INCONSISTENCY
        assert not any(n.startswith(("stroke:", "speed:")) for n in by)  # all or nothing
        assert pose.coupled.feasibility is not Feasibility.FEASIBLE
    assert run.post_processing["motion_checks"] == "RuntimeError: attach failed"
    assert any("coupled motion checks not made: RuntimeError: attach failed" in line for line in run.logs)


def test_an_unreached_pose_leaves_every_run_pose_s_stroke_check_unassessed():
    poses = two_poses() + [{"id": "p3", "unit": "deg", "time_s": None, "values": {**POSE, "PIP_flex": 40}}]
    run = run_of(coupled_raw(poses=poses), BoomFinger(KeyboardInterrupt(), 2))  # cancel at the 2nd pose
    assert run.execution is Execution.FAILED and Reason.CANCELLED.value in run.logs
    assert [p.pose_id for p in run.poses] == ["ref"]
    for pose in run.poses:
        by = by_name(pose.coupled)
        for cid in ("c-pip", "c-both"):
            assert by[f"stroke:{cid}"].outcome is Outcome.UNASSESSED
            assert by[f"stroke:{cid}"].reason is Reason.CANCELLED
        assert pose.coupled.feasibility is not Feasibility.FEASIBLE


def test_a_single_pose_coupled_solution_is_unchanged_by_no_motion_checks():
    from griplab.core.multijoint import with_checks

    s = coupled_of(run_pipeline(coupled_analytic_case(), PlanarFinger()))
    assert with_checks(s, ()) == s
    # the unsolved single pose is the one whose feasibility is recomputed from no checks at all
    unsolved = coupled_of(run_of(coupled_raw([C_PIP, C_COINCIDENT])))
    assert unsolved.status == "unassessed" and unsolved.checks == ()
    assert with_checks(unsolved, ()) == unsolved


def test_a_single_pose_coupled_run_never_carries_a_motion_checks_check(monkeypatch):
    import griplab.pipeline as pipeline

    def boom(run):
        raise ValueError("boom")

    monkeypatch.setattr(pipeline, "coupled_motion_checks", boom)
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    assert "motion_checks" not in {c.name for c in coupled_of(run).checks}
    assert run.post_processing == {}
    assert coupled_of(run).feasibility is Feasibility.FEASIBLE


def test_a_failed_stroke_check_makes_an_unsolved_set_infeasible():
    # a failed check beats an unknown: the same rule as a single pose's length_range check and
    # the single-joint summary
    raw = coupled_raw([C_PIP, C_COINCIDENT], poses=two_poses())
    raw["hardware"] = {**raw["hardware"], "stroke": 0.1}  # below c-pip's span of about 0.375 mm
    run = run_of(raw)
    for pose in run.poses:
        s = pose.coupled
        assert s.status == "unassessed" and all(f is None for f in s.forces_N)
        assert by_name(s)["stroke:c-pip"].outcome is Outcome.FAIL
        assert s.feasibility is Feasibility.INFEASIBLE
        assert Reason.STROKE_EXCEEDED in coupled_reasons(s)


def test_a_sweep_with_no_load_stays_unassessed_although_its_stroke_passes():
    raw = {**coupled_raw(poses=two_poses()), "load": None}
    for pose in run_of(raw).poses:
        by = by_name(pose.coupled)
        assert by["stroke:c-pip"].outcome is Outcome.PASS and by["stroke:c-both"].outcome is Outcome.PASS
        assert pose.coupled.feasibility is Feasibility.UNASSESSED


def timed_path_raw(speed, speed_unit=None):
    raw = coupled_raw()
    raw["pose_range"] = {"base": "ref", "mode": "coordinated", "samples": 3, "duration_s": 2,
                         "vary": {"PIP_flex": {"start": 40, "stop": 50, "unit": "deg"}}}
    raw["hardware"] = {**raw["hardware"], "speed": speed}
    if speed_unit is not None:
        raw["hardware"]["speed_unit"] = speed_unit
    return raw


def test_a_timed_coupled_path_within_its_speed_rating_is_feasible():
    run = run_of(timed_path_raw(1000, "mm/s"))
    assert len(run.poses) == 4
    for pose in run.poses:
        by = by_name(pose.coupled)
        for cid in ("c-pip", "c-both"):
            assert by[f"speed:{cid}"].outcome is Outcome.PASS and by[f"speed:{cid}"].value > 0
        assert pose.coupled.feasibility is Feasibility.FEASIBLE


def test_a_null_speed_rating_on_a_timed_coupled_path_is_unassessed():
    run = run_of(timed_path_raw(None))
    for pose in run.poses:
        speed = by_name(pose.coupled)["speed:c-pip"]
        assert speed.outcome is Outcome.UNASSESSED and speed.reason is Reason.LIMIT_UNKNOWN
        assert speed.value is not None  # the rate is known; only the rating is not
        assert pose.coupled.feasibility is Feasibility.UNASSESSED


def test_an_independent_grid_coupled_sweep_within_its_ratings_is_feasible():
    raw = coupled_raw()
    raw["pose_range"] = {"base": "ref", "mode": "independent_grid",
                         "vary": {"PIP_flex": {"start": 30, "stop": 40, "step": 5, "unit": "deg"}}}
    run = run_of(raw)
    assert [p.pose_id for p in run.poses] == ["ref", "grid-0001", "grid-0002", "grid-0003"]
    for pose in run.poses:
        by = by_name(pose.coupled)
        assert by["stroke:c-pip"].outcome is Outcome.PASS
        assert by["speed:c-pip"].outcome is Outcome.NOT_APPLICABLE
        assert by["speed:c-pip"].reason is Reason.NOT_TIMED
        assert pose.coupled.feasibility is Feasibility.FEASIBLE


def test_geometry_failing_at_one_pose_leaves_that_actuator_s_stroke_unassessed_at_every_pose():
    # A at the distal end of Iphalanx1 and B on Iphalanx2 at the same offset: the ends meet only
    # at PIP 0, so the geometry fails at that pose alone
    one = cand("one-pose", "Iphalanx1", (0.045, -0.01, 0.0), "Iphalanx2", (0.0, -0.01, 0.0))
    poses = [{"id": "ref", "unit": "deg", "time_s": None, "values": {**POSE, "PIP_flex": 0}},
             {"id": "p2", "unit": "deg", "time_s": None, "values": dict(POSE)}]
    run = run_of(coupled_raw([C_PIP, one], poses=poses))
    first, second = run.poses
    assert first.candidates[1].error is Reason.COINCIDENT_ENDPOINTS
    assert second.candidates[1].error is None and second.candidates[1].geometry is not None
    for pose in run.poses:
        by = by_name(pose.coupled)
        assert by["stroke:one-pose"].outcome is Outcome.UNASSESSED
        assert by["stroke:one-pose"].reason is Reason.COINCIDENT_ENDPOINTS
        assert by["stroke:c-pip"].outcome is Outcome.PASS
        assert pose.coupled.feasibility is not Feasibility.FEASIBLE


def test_a_single_pose_coupled_run_has_no_motion_checks():
    s = coupled_of(run_pipeline(coupled_analytic_case(), PlanarFinger()))
    names = {c.name for c in s.checks}
    assert not any(n.startswith(("stroke:", "speed:")) for n in names)


def test_a_failed_cross_check_in_a_coupled_sweep_is_unassessed_at_every_pose():
    run = run_of(coupled_raw(poses=two_poses()), SkewedJacobianFinger())
    assert len(run.poses) == 2
    for pose in run.poses:
        assert pose.error is None
        by = {c.name: c for c in pose.coupled.checks}
        for cr in pose.candidates:
            assert cr.geometry.cross_check.outcome is Outcome.FAIL
            row = by[f"transmission_vs_dLdq:{cr.candidate_id}"]
            assert row.outcome is Outcome.UNASSESSED and row.reason is Reason.STEP_CHECK_FAILED
        assert pose.coupled.feasibility is Feasibility.UNASSESSED


def test_an_infeasible_coupled_set_on_an_untrusted_transmission_names_the_failed_cross_check():
    tight = {**raw_analytic()["hardware"], "max_push": 1, "max_pull": 1}
    raw = coupled_raw()
    raw["hardware"] = tight
    run = run_of(raw, SkewedJacobianFinger())
    s = coupled_of(run)
    assert s.feasibility is Feasibility.INFEASIBLE
    reasons = coupled_reasons(s)
    assert Reason.STEP_CHECK_FAILED in reasons
    rows = [r for r in per_pose_rows(run, "h") if r["output"] == "coupled_force"]
    assert rows and all("step_check_failed" in r["reason"] for r in rows)


def test_motion_checks_never_hide_an_infeasible_verdict():
    tight = {**raw_analytic()["hardware"], "max_push": 1, "max_pull": 1}
    raw = coupled_raw([C_PIP, C_BOTH], poses=two_poses())
    raw["hardware"] = tight
    run = run_of(raw)
    assert all(p.coupled.feasibility is Feasibility.INFEASIBLE for p in run.poses)


# ------------------------------------------------------------------ post-processing: a coupled run makes no summaries or comparison


def test_a_coupled_run_makes_no_summaries_or_comparison_and_says_why():
    run = run_of(coupled_raw(poses=two_poses()))
    assert run.summaries == [] and run.comparison is None
    assert run.post_processing == {}  # not a failure
    pp = build_report_for(run)["post_processing"]
    assert pp == {
        "summaries": {"status": "not_applicable", "reason": COUPLED_REASON},
        "comparison": {"status": "not_applicable", "reason": COUPLED_REASON},
    }


def test_a_coupled_run_with_no_candidates_still_reports_the_coupled_reason():
    pp = build_report_for(run_of(coupled_raw([])))["post_processing"]
    assert pp["summaries"] == {"status": "not_applicable", "reason": COUPLED_REASON}


def test_a_single_run_without_candidates_keeps_a_null_reason():
    raw = raw_analytic()
    raw["candidates"] = []
    pp = build_report_for(run_of(raw))["post_processing"]
    assert pp["summaries"] == {"status": "not_applicable", "reason": None}


def build_report_for(run, reference=None):
    return build_report(
        run, run_id="r", started_utc="s", finished_utc="f", model_identity={"backend": "analytic"},
        environment={}, reference=reference,
    )


# ------------------------------------------------------------------ rows and series


def rows_of(run):
    return per_pose_rows(run, input_sha256(run.case.raw))


def test_per_pose_rows_carry_forces_residuals_support_and_unassigned_demand():
    run = run_pipeline(coupled_analytic_case(assist_fraction=0.5), PlanarFinger())
    s = coupled_of(run)
    rows = rows_of(run)
    assert all(tuple(r) == PER_POSE_COLUMNS for r in rows)
    forces = {r["candidate_id"]: r for r in rows if r["output"] == "coupled_force"}
    assert set(forces) == {"c-pip", "c-both"}
    for cid, f in zip(s.actuator_ids, s.forces_N):
        assert forces[cid]["value"] == f and forces[cid]["unit"] == "N"
        assert forces[cid]["status"] == s.feasibility.value
        assert forces[cid]["source"] == s.source.value
    resid = {r["output"]: r for r in rows if r["output"].startswith("coupled_residual_torque:")}
    for coord, v in zip(s.coordinate_order, s.residual_Nm):
        assert resid[f"coupled_residual_torque:{coord}"]["value"] == v
        assert resid[f"coupled_residual_torque:{coord}"]["status"] == "ok"
    support = {r["output"]: r for r in rows if r["output"].startswith("coupled_support_torque:")}
    assert set(support) == {f"coupled_support_torque:{c}" for c in s.support_torque_Nm}
    unassigned = {r["output"]: r for r in rows if r["output"].startswith("coupled_unassigned_demand:")}
    hold = dict(zip(run.poses[0].demand.coordinate_order, run.poses[0].demand.holding_Nm))
    for coord in TARGETS:
        # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
        assert unassigned[f"coupled_unassigned_demand:{coord}"]["value"] == pytest.approx(
            0.5 * hold[coord], abs=1e-9)
    # candidates still carry their geometry rows, and no per-candidate required_force row
    assert any(r["candidate_id"] == "c-pip" and r["output"] == "actuator_length" for r in rows)
    assert not any(r["output"].startswith("required_force") for r in rows)


def test_unknown_coupled_rows_have_a_status_and_a_reason():
    raw = coupled_raw()
    raw["load"] = None
    rows = rows_of(run_of(raw))
    unknown = [r for r in rows if r["value"] is None and r["output"].startswith("coupled_")]
    assert unknown
    assert all(r["status"] and r["reason"] for r in unknown)
    assert all(r["status"] != "ok" for r in unknown)


def test_series_has_one_row_per_actuator_per_pose_and_no_residual_value():
    run = run_of(coupled_raw(poses=two_poses()))
    rows = series_rows(run)
    assert [(r["candidate_id"], r["pose_id"]) for r in rows] == [
        ("c-pip", "ref"), ("c-both", "ref"), ("c-pip", "p2"), ("c-both", "p2"),
    ]
    first = rows[0]
    assert first["force_N"] == coupled_of(run).forces_N[0]
    assert first["length_m"] == run.poses[0].candidates[0].geometry.length_m
    assert first["residual_Nm"] == ""
    assert "per joint" in first["status"] or "per_joint" in first["status"]
    assert first["status"] != "ok" and first["source"] == "synthetic_fixture"
    assert [r["pose_index"] for r in rows] == [0, 0, 1, 1]


def test_series_rows_of_unknown_forces_name_the_reason():
    raw = coupled_raw()
    raw["load"] = None
    rows = series_rows(run_of(raw))
    assert [r["force_N"] for r in rows] == ["", ""]
    assert all(r["status"] == Reason.LOAD_UNKNOWN.value for r in rows)


def test_series_rows_of_a_failed_pose_say_so():
    poses = [{"id": "ref", "unit": "deg", "time_s": None, "values": dict(POSE)},
             {"id": "bad", "unit": "deg", "time_s": None, "values": {"MCP2_flex": 0, "PIP_flex": 30}}]
    run = run_of(coupled_raw(poses=poses))
    rows = [r for r in series_rows(run) if r["pose_id"] == "bad"]
    assert len(rows) == 2 and all(r["force_N"] == "" and r["status"] for r in rows)


# ------------------------------------------------------------------ report


def test_report_json_carries_the_coupled_block_and_never_infinity():
    run = run_pipeline(coupled_analytic_case(), PlanarFinger())
    report = build_report_for(run)
    block = report["poses"][0]["coupled"]
    assert block["status"] == "exact" and block["source"] == "synthetic_fixture"
    assert block["actuator_ids"] == ["c-pip", "c-both"]
    assert set(block["support_torque_Nm"]) == set(PlanarFinger().independent_coordinates()) - set(TARGETS)
    assert block["feasibility"] == "feasible"
    text = json.dumps(report, allow_nan=False)
    assert "Infinity" not in text and "NaN" not in text


def test_report_json_with_unlimited_hardware_has_no_infinite_bounds_in_it():
    raw = coupled_raw()
    raw["hardware"] = None
    run = run_of(raw)
    json.dumps(build_report_for(run), allow_nan=False)
    assert coupled_of(run).feasibility is Feasibility.UNASSESSED


# ------------------------------------------------------------------ the CLI


def write_case_file(tmp_path, raw, name="case.json"):
    p = tmp_path / name
    p.write_text(json.dumps(raw), encoding="utf-8")
    return p


def cli_run(tmp_path, raw, capsys, out="out"):
    code = cli.main(["run", str(write_case_file(tmp_path, raw)), "--out", str(tmp_path / out),
                     "--backend", "analytic"])
    return code, capsys.readouterr().out.splitlines()


def bundle_of(tmp_path, out="out") -> Path:
    (d,) = [p for p in (tmp_path / out).iterdir() if not p.name.startswith(".")]
    return d


def test_cli_prints_one_coupled_line_per_pose_and_a_clean_head(tmp_path, capsys):
    code, lines = cli_run(tmp_path, coupled_raw(), capsys)
    assert code == 0
    assert lines[0].startswith("OK:") and "POST-PROCESSING" not in lines[0]
    (line,) = [x for x in lines if x.startswith("coupled ref:")]
    assert "exact (min_total_force_L1)" in line
    assert "forces c-pip " in line and "c-both " in line and " N" in line
    assert "max |residual|" in line and "N·m" in line
    assert "feasibility feasible" in line and line.endswith("[synthetic_fixture]")
    assert not any(x.startswith("POST-PROCESSING ERRORS") for x in lines)
    # no per-candidate solution lines and no flood of coupled_ rows
    assert not any(x.startswith("ref c-pip") for x in lines)
    assert not any("coupled_residual_torque" in x for x in lines)
    assert not any(x.startswith("summary ") or x.startswith("comparison") for x in lines)


def test_cli_coupled_line_for_an_unassessed_pose_shows_unknown_never_zero(tmp_path, capsys):
    raw = coupled_raw()
    raw["load"] = None
    code, lines = cli_run(tmp_path, raw, capsys)
    assert code == 0
    (line,) = [x for x in lines if x.startswith("coupled ref:")]
    assert "unassessed" in line and "load_unknown" in line and "0 N" not in line


def test_cli_coupled_line_for_an_approximate_pose_says_infeasible_with_residuals(tmp_path, capsys):
    raw = coupled_raw([C_PIP, C_BOTH, C_WIDE])
    raw["hardware"] = {**raw["hardware"], "max_push": 1, "max_pull": 1}
    code, lines = cli_run(tmp_path, raw, capsys)
    assert code == 0  # feasibility never sets the exit code
    (line,) = [x for x in lines if x.startswith("coupled ref:")]
    assert "approximate (bounded_least_squares)" in line and "infeasible" in line
    assert "max |residual|" in line and "approximate_only" in line


def test_cli_a_failed_geometry_makes_the_head_name_the_candidate_errors(tmp_path, capsys):
    bad = C_COINCIDENT
    code, lines = cli_run(tmp_path, coupled_raw([C_PIP, bad]), capsys)
    assert code == 0
    assert lines[0].startswith("COMPLETED WITH CANDIDATE ERRORS:")
    assert any(x.startswith("ref coincident: failed (coincident_endpoints)") for x in lines)
    (line,) = [x for x in lines if x.startswith("coupled ref:")]
    assert "unassessed" in line and "'coincident'" in line


def test_cli_bundle_has_the_coupled_csv_rows_and_series(tmp_path, capsys):
    code, _ = cli_run(tmp_path, coupled_raw(poses=two_poses()), capsys)
    assert code == 0
    d = bundle_of(tmp_path)
    series = list(csv.DictReader(open(d / "series.csv", encoding="utf-8")))
    assert len(series) == 4 and {r["candidate_id"] for r in series} == {"c-pip", "c-both"}
    per_pose = list(csv.DictReader(open(d / "per_pose.csv", encoding="utf-8")))
    assert any(r["output"] == "coupled_force" for r in per_pose)
    report = json.loads((d / "report.json").read_text(encoding="utf-8"))
    assert report["post_processing"]["summaries"]["status"] == "not_applicable"
    assert all(p["coupled"]["status"] == "exact" for p in report["poses"])


def test_cli_multi_pose_coupled_line_is_feasible_when_the_motion_fits(tmp_path, capsys):
    _, lines = cli_run(tmp_path, coupled_raw(poses=two_poses()), capsys)
    coupled = [x for x in lines if x.startswith("coupled ")]
    assert len(coupled) == 2 and all("feasibility feasible" in x for x in coupled)
    assert not any("not_modelled" in x for x in coupled)


def test_cli_a_failure_in_the_motion_checks_exits_7(tmp_path, capsys, monkeypatch):
    import griplab.pipeline as pipeline

    def boom(run):
        raise ValueError("boom")

    monkeypatch.setattr(pipeline, "coupled_motion_checks", boom)
    code, lines = cli_run(tmp_path, coupled_raw(poses=two_poses()), capsys)
    assert code == cli.EXIT_POST_PROCESSING == 7
    assert lines[0].startswith("COMPLETED WITH POST-PROCESSING ERRORS:")
    assert "motion_checks not made" in lines[0]
    report = json.loads((bundle_of(tmp_path) / "report.json").read_text(encoding="utf-8"))
    assert report["post_processing"]["motion_checks"] == {"status": "failed", "reason": "ValueError: boom"}


def test_cli_a_motion_check_failure_with_a_failed_pose_exits_5_and_names_it_second(
    tmp_path, capsys, monkeypatch
):
    import griplab.pipeline as pipeline

    def boom(run):
        raise ValueError("boom")

    monkeypatch.setattr(pipeline, "coupled_motion_checks", boom)
    poses = two_poses() + [{"id": "p3", "unit": "deg", "time_s": None, "values": {**POSE, "PIP_flex": 40}}]
    poses[1]["values"]["PIP_flex"] = 200  # outside the PIP range: the pose fails
    code, lines = cli_run(tmp_path, coupled_raw(poses=poses), capsys)
    assert code == cli.EXIT_PARTIAL == 5  # missing poses outrank a missing post-processing step
    assert lines[0].startswith("PARTIAL:")
    assert lines[1] == "POST-PROCESSING ERRORS: motion_checks not made: ValueError: boom"


def test_cli_multi_pose_coupled_line_names_stroke_exceeded(tmp_path, capsys):
    raw = coupled_raw(poses=two_poses())
    raw["hardware"] = {**raw["hardware"], "stroke": 0.1}
    _, lines = cli_run(tmp_path, raw, capsys)
    coupled = [x for x in lines if x.startswith("coupled ")]
    assert len(coupled) == 2
    assert all("feasibility infeasible" in x and "stroke_exceeded" in x for x in coupled)


def test_cli_zero_candidates_says_so(tmp_path, capsys):
    code, lines = cli_run(tmp_path, coupled_raw([]), capsys)
    assert code == 0
    assert any("note: coupled solver: no candidates" in x for x in lines)
    assert lines[0].startswith("OK:")


# ------------------------------------------------------------------ files and seeds


def test_the_coupled_case_file_carries_the_dorsal_seeds_unchanged():
    case = load_case(REPO / "cases" / "first_case_coupled_synthetic.json")
    assert case.candidates == (MCP_DORSAL, PIP_DORSAL, DIP_DORSAL)
    assert case.hardware == SYN
    pip = load_case(REPO / "cases" / "first_case_pip_synthetic.json")
    assert case.poses == pip.poses and case.load == pip.load and case.model == pip.model
    assert case.scope.solver == "coupled"
    assert case.scope.target_coordinates == case.scope.demand_coordinates
    assert case.scope.human_contribution_Nm == {"MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0}
    assert case.scope.assist_fraction == 1.0


# ------------------------------------------------------------------ real model


@pytest.mark.opensim
def test_pipeline_coupled_real_model_three_dorsal_seeds(fresh_backend):
    case = load_case(REPO / "cases" / "first_case_coupled_synthetic.json")
    run = run_pipeline(case, fresh_backend)
    assert run.execution is Execution.COMPLETED and run.poses[0].error is None
    pose = run.poses[0]
    s = pose.coupled
    assert s.status == "exact" and s.objective == "min_total_force_L1"
    assert s.actuator_ids == ("mcp-dorsal", "pip-dorsal", "dip-dorsal")
    assert s.coordinate_order == ("MCP2_flex", "PIP_flex", "DIP_flex") and s.rank == 3
    assert s.diagnostics == ()
    tau = np.array(pose.demand.assistance_Nm)
    R = np.array(s.matrix_m_per_rad)
    f = np.array(s.forces_N)
    # each force is its own joint's tau / R, to 1e-6 relative (the matrix is diagonal)
    assert f == pytest.approx(tau / np.diag(R), rel=1e-6)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9
    assert f == pytest.approx((12.45, 14.91, 4.23), abs=0.01)  # a loose sanity check only
    # the dorsal MCP mount also loads MCP2_lateral; the ideal support absorbs it, and it is reported
    assert s.support_torque_Nm["MCP2_lateral"] != 0.0
    assert s.support_torque_Nm["MCP2_lateral"] == pytest.approx(0.00382 * f[0], rel=2e-2)
    assert set(s.support_torque_Nm) == set(fresh_backend.independent_coordinates()) - set(
        case.scope.target_coordinates)
    assert s.unassigned_demand_Nm == {"MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0}
    assert s.feasibility is Feasibility.FEASIBLE and s.source is Source.SYNTHETIC_FIXTURE
    # the preserved-reference check ran on this pose and passed
    assert pose.reference_check is not None and pose.reference_check.outcome is Outcome.PASS
    # the false zero-leverage alarms are gone; the real non-target torque note stays
    by = {c.candidate_id: [w[0] for w in c.geometry.warnings] for c in pose.candidates}
    assert all(Reason.ZERO_LEVERAGE not in w for w in by.values())
    assert Reason.NON_TARGET_TORQUE in by["mcp-dorsal"]


# ------------------------------------------------------------------ series rows of an approximate pose

APPROX_STATUS = "approximate_bounded_fit_not_required_force"


def tight_raw(**kw):
    raw = coupled_raw([C_PIP, C_BOTH, C_WIDE], **kw)
    raw["hardware"] = {**raw["hardware"], "max_push": 1, "max_pull": 1}
    return raw


def test_series_rows_of_an_approximate_pose_never_carry_the_exact_row_status():
    run = run_of(tight_raw(poses=two_poses()))
    assert all(p.coupled.status == "approximate" for p in run.poses)
    rows = series_rows(run)
    assert len(rows) == 6
    for r in rows:
        assert r["status"] == APPROX_STATUS and r["force_N"] != ""  # the fitted force is kept
        assert r["residual_Nm"] == ""
    # an exact pose keeps the exact-row status
    exact = series_rows(run_of(coupled_raw()))
    assert {r["status"] for r in exact} == {"per_joint_residuals_see_per_pose_csv"}


def test_a_mixed_sweep_labels_each_pose_by_its_own_status():
    raw = coupled_raw([C_PIP, C_BOTH], poses=two_poses())
    # the first pose needs 6.5 N on the PIP actuator, the second 5.1 N: a 6 N rating splits them
    raw["hardware"] = {**raw["hardware"], "max_push": 6.0, "max_pull": 6.0}
    run = run_of(raw)
    statuses = [p.coupled.status for p in run.poses]
    assert "approximate" in statuses and "exact" in statuses
    by_pose = {r["pose_id"]: r["status"] for r in series_rows(run)}
    for pose, s in zip(run.poses, statuses):
        want = APPROX_STATUS if s == "approximate" else "per_joint_residuals_see_per_pose_csv"
        assert by_pose[pose.pose_id] == want


# ------------------------------------------------------------------ approximate result through the pipeline: a force held on a bound is unassessed


def test_a_pull_only_seed_that_needs_a_push_is_unassessed_not_no_force_required():
    raw = coupled_raw([C_PIP, C_BOTH])
    raw["candidates"][0]["allowed_direction"] = "push"  # c-pip needs a pull here (force < 0)
    run = run_of(raw)
    s = coupled_of(run)
    assert s.status == "approximate" and s.feasibility is Feasibility.INFEASIBLE
    by = {c.name: c for c in s.checks}
    assert by["direction:c-pip"].outcome is Outcome.UNASSESSED
    assert by["direction:c-pip"].reason is Reason.APPROXIMATE_ONLY
    assert "no force required" not in (by["direction:c-pip"].message or "")


def test_an_over_rating_load_is_unassessed_on_the_capped_actuator():
    s = coupled_of(run_of(tight_raw()))
    held = [c for c in s.checks if c.name.startswith("force_limit:")
            and c.outcome is Outcome.UNASSESSED and c.reason is Reason.APPROXIMATE_ONLY]
    assert held and s.feasibility is Feasibility.INFEASIBLE


# ------------------------------------------------------------------ direction flips between exactly solved poses

FLIP_NOTE = "discrete samples only; no continuous-motion guarantee"
BIG_HW = {"id": "synthetic-actuator-v0", "max_push": 1e9, "max_pull": 1e9, "force_unit": "N",
          "min_length": 0, "max_length": 1000, "stroke": 1000, "length_unit": "mm",
          "speed": None, "source": "synthetic_test_only"}


def flip_sweep_raw():
    """The planar flip fixture (R_PIP crosses zero near 32 deg) run as a coupled set."""
    from fixtures.planar import planar_sweep_raw

    raw = planar_sweep_raw(hardware=BIG_HW)
    raw["scope"].update({"solver": "coupled", "target_coordinates": ["PIP_flex"],
                         "human_contribution_Nm": {"PIP_flex": 0.0}})
    return raw


def test_a_coupled_sweep_reports_a_direction_flip_in_the_run_the_log_and_the_report():
    run = run_of(flip_sweep_raw())
    assert all(p.coupled.status == "exact" for p in run.poses)
    flips = run.coupled_warnings
    assert len(flips) == 1
    (w,) = flips
    assert w.reason is Reason.FORCE_DIRECTION_CHANGE and w.actuator_id == "planar-1"
    assert {w.previous_direction, w.direction} == {"push", "pull"}
    # the pose ids bracket the 32 deg crossing
    assert (w.previous_pose_id, w.pose_id) == ("grid-0007", "grid-0008")
    assert FLIP_NOTE in w.message
    assert any("force direction change" in line and "coupled_warnings" in line for line in run.logs)
    report = build_report_for(run)
    (item,) = report["coupled_warnings"]
    assert item["reason"] == "force_direction_change" and item["actuator_id"] == "planar-1"
    assert item["pose_id"] == "grid-0008" and item["previous_pose_id"] == "grid-0007"
    assert FLIP_NOTE in item["message"]


def test_a_coupled_run_without_a_flip_has_an_empty_warning_list():
    run = run_of(coupled_raw(poses=two_poses()))
    assert run.coupled_warnings == []
    assert build_report_for(run)["coupled_warnings"] == []
    assert build_report_for(run_pipeline(parse_case(raw_analytic()), PlanarFinger()))["coupled_warnings"] == []


def test_cli_prints_a_warning_line_for_each_coupled_direction_flip(tmp_path, capsys):
    code, lines = cli_run(tmp_path, flip_sweep_raw(), capsys)
    assert code == 0
    warns = [x for x in lines if x.startswith("warning: force_direction_change")]
    assert len(warns) == 1
    assert "planar-1" in warns[0] and "grid-0007" in warns[0] and "grid-0008" in warns[0]
    assert FLIP_NOTE in warns[0]
    report = json.loads((bundle_of(tmp_path) / "report.json").read_text(encoding="utf-8"))
    assert len(report["coupled_warnings"]) == 1


@pytest.mark.opensim
def test_real_model_coupled_pip_sweep_reports_the_pip_dorsal_flip(fresh_backend):
    raw = copy.deepcopy(load_case(REPO / "cases" / "first_case_coupled_synthetic.json").raw)
    raw["pose_range"] = {"base": "ref", "mode": "independent_grid",
                         "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 30, "unit": "deg"}}}
    run = run_pipeline(parse_case(raw), fresh_backend)
    assert run.execution is Execution.COMPLETED
    by_pose = {p.pose_id: p.coupled for p in run.poses}

    def pip(pose):
        sol = by_pose[pose]
        return sol.forces_N[sol.actuator_ids.index("pip-dorsal")]

    assert by_pose["grid-0002"].status == "exact" and pip("grid-0002") > 0
    assert by_pose["grid-0004"].status == "exact" and pip("grid-0004") < 0
    assert by_pose["grid-0003"].status == "approximate"  # PIP 60: needs more than the 20 N rating
    flips = [w for w in run.coupled_warnings if w.actuator_id == "pip-dorsal"]
    assert [(w.previous_pose_id, w.pose_id) for w in flips] == [("grid-0002", "grid-0004")]
    assert flips[0].reason is Reason.FORCE_DIRECTION_CHANGE and FLIP_NOTE in flips[0].message


# ------------------------------------------------------------------ sensitivity refuses a coupled case; unsolved sets name the cause


def test_sampling_sensitivity_refuses_a_coupled_case():
    from griplab.core.states import GripLabError
    from griplab.sensitivity import sampling_sensitivity

    with pytest.raises(GripLabError) as e:
        sampling_sensitivity(parse_case(flip_sweep_raw()), PlanarFinger)
    assert e.value.reason is Reason.UNSUPPORTED_SCOPE and "coupled" in e.value.message


def test_healthy_actuators_in_an_unsolved_set_say_the_set_was_not_solved():
    bad = C_COINCIDENT
    rows = series_rows(run_of(coupled_raw([C_PIP, bad])))
    by_id = {r["candidate_id"]: r for r in rows}
    assert by_id["c-pip"]["status"] == "coupled_set_not_solved"  # not "coincident_endpoints"
    assert by_id["coincident"]["status"] == Reason.COINCIDENT_ENDPOINTS.value
    assert by_id["c-pip"]["force_N"] == "" and by_id["coincident"]["force_N"] == ""


def test_private_cli_helpers_work_on_a_fresh_import(tmp_path):
    """``cli`` imports the pipeline lazily; a helper called before ``cli.main`` must load it itself."""
    child = f"""
import argparse, json
from pathlib import Path
from griplab import cli
from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.pipeline import run_pipeline

raw = json.loads(Path({str(REPO / "tests/fixtures/analytic_case.json")!r}).read_text(encoding="utf-8"))
raw["poses"] += [dict(raw["poses"][0], id="again")]
run = run_pipeline(parse_case(raw), PlanarFinger())
coupled = run_pipeline(parse_case(json.loads({json.dumps(coupled_raw())!r})), PlanarFinger()).poses[0].coupled
assert not cli._RUNTIME_LOADED
out = Path({str(tmp_path)!r})
args = argparse.Namespace(backend="analytic", model=None)
for call in (
    lambda: cli._coupled_line("ref", coupled),
    lambda: cli._source_label(run),
    lambda: cli._summary_line(run.summaries[0]),
    lambda: cli._comparison_line(run),
    lambda: cli._no_feasible_detail(run),
    lambda: cli._post_processing_failures(run),
    lambda: cli._write_json(out / "x.json", {{"a": 1}}),
    lambda: cli._run_into(args, run.case, None, "rid", out / "runs"),
):
    for name in cli._LAZY_NAMES:  # back to the state of a fresh import
        vars(cli).pop(name, None)
    cli._RUNTIME_LOADED = False
    call()
"""
    env = {**os.environ, "PYTHONPATH": str(REPO / "src")}
    done = subprocess.run([sys.executable, "-c", child], cwd=REPO, env=env, capture_output=True, text=True, check=False)
    assert done.returncode == 0, done.stdout + done.stderr
