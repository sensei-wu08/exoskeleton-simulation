"""The sensitivity report (G11): numerical and physical-assumption sections."""
import dataclasses
import os
import re
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

from fixtures.helpers import alive, assert_dies, cache_git_identity  # noqa: F401
from fixtures.planar import make_endpoints_coincident, raw_analytic
from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.states import GripLabError, Reason, Source
from griplab.pipeline import run_pipeline
from griplab.report import to_jsonable
from griplab.sensitivity import run_report
from griplab import sensitivity

REPO = Path(__file__).resolve().parent.parent
# nan / inf as a whole word (the word "infeasible" is a legitimate verdict and must pass)
NON_FINITE_WORD = re.compile(r"(?<![a-z])[+-]?(nan|inf|infinity)(?![a-z])")


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def analytic_text(tmp_path_factory) -> str:
    out = tmp_path_factory.mktemp("report") / "s.md"
    run_report(backend="analytic", out=out)
    return read(out)


@pytest.fixture(scope="module")
def opensim_text(lm, tmp_path_factory) -> str:
    if lm is None:  # --require-opensim without a model: the test bodies are already failures
        return ""
    out = tmp_path_factory.mktemp("opensim-report") / "s.md"
    run_report(backend="opensim", out=out, model=lm.path)
    return read(out)


def test_sensitivity_report_analytic_sections(tmp_path):
    out = tmp_path / "s.md"
    run_report(backend="analytic", out=out)
    text = read(out)
    assert "## Numerical sensitivity" in text and "## Physical-assumption sensitivity" in text
    assert "nan" not in text.lower()
    assert NON_FINITE_WORD.search(text.lower()) is None


def test_the_two_sections_are_separate_and_ordered(analytic_text):
    i = analytic_text.index("## Numerical sensitivity")
    j = analytic_text.index("## Physical-assumption sensitivity")
    assert i < j


def test_header_states_what_the_report_is_and_is_not(analytic_text):
    head = analytic_text[: analytic_text.index("## Numerical sensitivity")]
    assert re.search(r"Date \(UTC\): \d{4}-\d{2}-\d{2}", head)
    assert "Backend: analytic" in head
    assert "not a physical validation" in head
    assert "synthetic_fixture" in head  # source labels
    assert "synthetic-actuator-v0" in head and "synthetic_test_only" in head
    assert "computed" in head  # said only to deny it: results are not computed end to end
    assert "Git commit:" in head


def test_numerical_section_has_all_four_groups(analytic_text):
    num = analytic_text[
        analytic_text.index("## Numerical sensitivity") : analytic_text.index(
            "## Physical-assumption sensitivity"
        )
    ]
    assert "### Derivative step" in num
    for step in ("0.0001", "1e-05", "5e-06", "1e-06", "1e-07"):
        assert f"step {step} rad" in num
    assert "### Pose-sampling refinement" in num
    assert "x2" in num and "x4" in num
    assert "### Residual tolerance" in num
    for v in ("1e-08", "1e-06", "0.0001"):
        assert f"residual tolerance {v} N" in num
    assert "### Near-zero R threshold" in num
    for v in ("1e-08", "1e-06", "0.0001"):
        assert f"near-zero R threshold {v} m/rad" in num


def test_threshold_rows_state_the_verdict_counts_and_changes_explicitly(analytic_text):
    for line in re.findall(r"^- (?:residual tolerance|near-zero R threshold) .*$", analytic_text, re.M):
        assert "verdicts:" in line
        assert "no verdict changes from the default" in line or "differs from the default at" in line


def test_physical_section_covers_every_assumption(analytic_text):
    phys = analytic_text[analytic_text.index("## Physical-assumption sensitivity") :]
    for end in "AB":
        for axis in "xyz":
            for sign in "+-":
                assert f"attachment {end} {sign}1 mm along local {axis}" in phys
    assert "load magnitude x0.5" in phys and "load magnitude x2" in phys
    assert "load direction rotated +10 deg about ground z" in phys
    assert "load direction rotated -10 deg about ground z" in phys
    for axis in "xyz":
        for sign in "+-":
            assert f"contact point {sign}1 mm along local {axis}" in phys
    assert "required actuator force" in phys and "PIP_flex holding torque" in phys


def test_every_row_has_input_output_change_and_relative_change(analytic_text):
    rows = [ln for ln in analytic_text.splitlines() if ln.startswith("| ") and not ln.startswith("| ---")]
    data = [r for r in rows if not r.startswith("| Input ")]
    assert len(data) > 50
    assert all(r.count("|") == 7 for r in data)  # Input | Output | Value | Change | Relative | Note


def test_default_step_row_reproduces_the_default_run(analytic_text):
    # s = 5e-6 is the default pair (1e-5, 5e-6): zero change in both outputs
    rows = [ln for ln in analytic_text.splitlines() if ln.startswith("| step 5e-06 rad")]
    assert len(rows) == 2
    for r in rows:
        cells = [c.strip() for c in r.strip("|").split("|")]
        assert cells[3] == "0", r  # change
        assert cells[4] in ("0", "0 %", "n/a (base 0)"), r


def test_report_solves_the_default_sweep_once_and_matches_fresh_runs(tmp_path, monkeypatch):
    sweep = parse_case(sensitivity._analytic_sweep_raw())
    solved, real = [], sensitivity.run_pipeline
    monkeypatch.setattr(sensitivity, "run_pipeline", lambda case, backend: solved.append(case) or real(case, backend))
    out = tmp_path / "s.md"
    run_report(backend="analytic", out=out)
    monkeypatch.undo()
    assert solved.count(sweep) == 1
    for field, values in (
        ("residual_Nm", sensitivity.RESIDUAL_TOLERANCES_NM),
        ("near_zero_R_m_per_rad", sensitivity.NEAR_ZERO_R_M_PER_RAD),
    ):
        for value in values:
            if value != getattr(sweep.tolerances, field):  # every override is still solved
                assert solved.count(sensitivity._with_tolerances(sweep, **{field: value})) == 1
    # the refinement section run from scratch is what the report holds
    assert "\n".join(sensitivity._refinement_section(sweep, PlanarFinger)) in read(out)
    # an "override" equal to the default is the same case, and a fresh run of it gives the same verdicts
    default, again = (run_pipeline(sweep, PlanarFinger()) for _ in range(2))
    for cid in (c.id for c in sweep.candidates):
        assert sensitivity._verdicts(again, cid) == sensitivity._verdicts(default, cid)
        assert sensitivity._motion_verdict(again, cid) == sensitivity._motion_verdict(default, cid)


# ------------------------------------------------------------------ helpers


def test_relative_change_is_text_when_the_base_is_zero_or_unknown():
    assert sensitivity._change_cells(0.0, 3.0) == ("3", "n/a (base 0)")
    assert sensitivity._change_cells(2.0, 3.0) == ("1", "50 %")
    assert sensitivity._change_cells(-3.5, -7.0) == ("-3.5", "100 %")  # a pull that doubled
    assert sensitivity._change_cells("unknown (zero_leverage)", 3.0)[1].startswith("unknown")
    assert sensitivity._change_cells(2.0, "failed (step_check_failed)")[1].startswith("unknown")
    for pair in ((0.0, 0.0), (1.0, 1.0), (0.0, 2.0), ("x", "y")):
        assert not NON_FINITE_WORD.search(" ".join(sensitivity._change_cells(*pair)).lower())


def test_a_failed_run_is_shown_as_text_with_its_reason_never_a_number():
    case = parse_case(sensitivity._analytic_raw())
    tight = dataclasses.replace(case.tolerances, step_abs_Nm=1e-300, step_rel=1e-300)
    probe = sensitivity._probe(dataclasses.replace(case, tolerances=tight), PlanarFinger)
    for value in (probe.holding_Nm, probe.R, probe.force_N):
        assert isinstance(value, str) and "step_check_failed" in value
    # and the table row built from it shows that text, with n/a changes
    rows = sensitivity._rows("in", sensitivity._probe(case, PlanarFinger), probe, "PIP_flex")
    assert all("step_check_failed" in r[2] and r[3] == "n/a" for r in rows)


def test_verdict_changes_say_no_change_when_nothing_differs():
    same = {"p0": ("feasible", "push", "-"), "p1": ("infeasible", "pull", "force_limit")}
    assert sensitivity._verdict_changes(same, dict(same), lambda pid: pid) == []
    other = dict(same, p1=("feasible", "pull", "-"))
    (change,) = sensitivity._verdict_changes(same, other, lambda pid: f"<{pid}>")
    assert "<p1>" in change and "infeasible" in change and "feasible" in change


def test_threshold_rows_reach_the_differs_branch_end_to_end(tmp_path, monkeypatch):
    # |R| at PIP_flex is below 1 m/rad everywhere on the fixture sweep, so a near-zero R threshold of
    # 1 m/rad turns every pose into zero leverage: the verdicts must change. If the override did not
    # reach the solver the row would say "no verdict changes" instead.
    monkeypatch.setattr(sensitivity, "NEAR_ZERO_R_M_PER_RAD", (1.0,))
    out = tmp_path / "s.md"
    run_report(backend="analytic", out=out)
    (line,) = re.findall(r"^- near-zero R threshold 1 m/rad.*$", read(out), re.M)
    assert "differs from the default at " in line and "→" in line and "zero_leverage" in line
    assert "no verdict changes" not in line


def test_prose_is_built_from_the_case_not_hard_coded():
    raw = sensitivity._analytic_sweep_raw()
    assert sensitivity._range_text(parse_case(raw)) == "PIP_flex 0 to 90 deg, step 5 deg"
    raw["pose_range"]["vary"]["PIP_flex"].update(stop=60, step=10)
    assert sensitivity._range_text(parse_case(raw)) == "PIP_flex 0 to 60 deg, step 10 deg"
    case = parse_case(sensitivity._analytic_raw())
    assert sensitivity._result_labels(case) == ["synthetic_fixture"]
    mount = dataclasses.replace(case.candidates[0], source=Source.COMPUTED)
    real_hw = dataclasses.replace(case.hardware, source="vendor datasheet")
    case = dataclasses.replace(case, hardware=real_hw, candidates=(mount,))
    assert sensitivity._result_labels(case) == ["computed"]


def test_range_text_says_so_when_the_case_has_no_pose_range():
    case = parse_case(sensitivity._analytic_raw())
    assert case.pose_range is None
    assert sensitivity._range_text(case) == "no pose_range"


def test_range_text_handles_a_coordinated_range():
    raw = sensitivity._analytic_sweep_raw()
    raw["pose_range"] = {
        "base": "ref",
        "mode": "coordinated",
        "samples": 7,
        "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}},
    }
    text = sensitivity._range_text(parse_case(raw))
    assert text == "PIP_flex 0 to 90 deg, 7 samples"
    raw["pose_range"]["vary"]["DIP_flex"] = {"start": 10, "stop": 45, "unit": "deg"}
    text = sensitivity._range_text(parse_case(raw))
    assert text == "PIP_flex 0 to 90 deg; DIP_flex 10 to 45 deg, 7 samples"
    assert "step" not in text


@pytest.mark.parametrize(
    "error", [RuntimeError("planted cause"), GripLabError(Reason.INVALID_INPUT, "planted cause")], ids=["crash", "pose error"]
)
@pytest.mark.parametrize("n_good", [0, 5])
def test_a_refined_sweep_that_failed_never_reads_as_no_events(error, n_good):
    class Failing(PlanarFinger):
        calls = 0

        def set_pose(self, *args, **kwargs):
            self.calls += 1
            if self.calls > n_good:
                raise error
            return super().set_pose(*args, **kwargs)

    sweep = parse_case(sensitivity._analytic_sweep_raw())
    lines = sensitivity._refinement_section(sweep, Failing, run_pipeline(sweep, PlanarFinger()))
    events = [ln for ln in lines if ln.startswith("- x")]
    assert len(events) == len(sensitivity.REFINEMENT_FACTORS)
    for line in events:
        assert "coarse run none; fine run unknown." in line  # the coarse run was solved in full
        assert "change interval): unknown." in line and "New zero-leverage poses: unknown." in line
        assert "Fine run not fully solved: " in line and "planted cause" in line


def test_an_incomplete_coarse_run_is_named_and_the_complete_fine_run_still_reads_none():
    class Failing(PlanarFinger):
        def set_pose(self, *args, **kwargs):
            raise RuntimeError("planted cause")

    sweep = parse_case(sensitivity._analytic_sweep_raw())
    lines = sensitivity._refinement_section(sweep, PlanarFinger, run_pipeline(sweep, Failing()))
    for line in (ln for ln in lines if ln.startswith("- x")):
        assert "coarse run unknown; fine run none." in line and "New zero-leverage poses: none." in line
        assert "Coarse run not fully solved: " in line and "planted cause" in line and "Fine run not" not in line


def test_the_cause_is_the_candidates_own_when_the_poses_ran():
    sweep = parse_case(sensitivity._analytic_sweep_raw())
    no_leverage = sensitivity._with_tolerances(sweep, near_zero_R_m_per_rad=1.0)
    coincident = parse_case(make_endpoints_coincident(raw_analytic()))  # an actuator with no length
    for case, cause in ((no_leverage, "zero_leverage"), (coincident, "failed (coincident_endpoints)")):
        run = run_pipeline(case, PlanarFinger())
        assert sensitivity._why_unsolved(run, case.candidates[0].id).startswith(cause)


def test_events_seen_in_an_incomplete_run_are_listed_as_such():
    run = run_pipeline(parse_case(sensitivity._analytic_sweep_raw()), PlanarFinger())
    seen = [run.poses[0].pose_id]
    whole = sensitivity._where(run, seen, "PIP_flex")
    assert sensitivity._where(run, seen, "PIP_flex", complete=False) == f"{whole} (incomplete run)"


def test_refinement_text_follows_the_sweep_mode():
    raw = sensitivity._analytic_sweep_raw()
    grid = sensitivity._refinement_text(parse_case(raw))
    assert grid == "the step divided by 2 and by 4"
    raw["pose_range"] = {
        "base": "ref",
        "mode": "coordinated",
        "samples": 7,
        "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}},
    }
    text = sensitivity._refinement_text(parse_case(raw))
    assert text == "the sample spacing divided by 2 and by 4 (samples (7 − 1)·factor + 1)"
    assert "step" not in text


def test_judged_against_text_follows_the_case_sources():
    case = parse_case(sensitivity._analytic_raw())
    assert sensitivity._judged_against(case) == "synthetic hardware, synthetic mount"
    mount = dataclasses.replace(case.candidates[0], source=Source.COMPUTED)
    real = dataclasses.replace(case, hardware=dataclasses.replace(case.hardware, source="vendor datasheet"),
                               candidates=(mount,))
    text = sensitivity._judged_against(real)
    assert "synthetic" not in text and "vendor datasheet" in text and "computed" in text
    none = dataclasses.replace(real, hardware=None)
    assert sensitivity._judged_against(none).startswith("no hardware profile")


def test_physical_rows_reuse_the_base_probe():
    case = parse_case(sensitivity._analytic_raw())
    base = sensitivity._probe(case, PlanarFinger)
    made = []

    def factory():
        made.append(1)
        return PlanarFinger()

    rows = sensitivity._physical_rows(case, factory, base)
    assert len(made) == 22 and len(rows) == 2 + 2 * 22  # variants only; the base run is not repeated


def test_load_rotation_is_not_applicable_for_a_body_frame_load():
    raw = sensitivity._analytic_raw()
    raw["load"]["force_frame"] = "Iphalanx3"
    case = parse_case(raw)
    rows = sensitivity._physical_rows(case, PlanarFinger, sensitivity._probe(case, PlanarFinger))
    rot = [r for r in rows if "rotated" in r[0]]
    assert len(rot) == 4  # two rotations x two outputs
    assert all("not applicable" in r[2] and "ground" in r[5] for r in rot)


def test_unknown_backend_is_refused(tmp_path):
    with pytest.raises(GripLabError) as ei:
        run_report(backend="nope", out=tmp_path / "s.md")
    assert ei.value.reason is Reason.INVALID_INPUT and not (tmp_path / "s.md").exists()


def test_report_refuses_to_overwrite_the_model_file(tmp_path):
    model = tmp_path / "m.osim"
    model.write_text("<x/>", encoding="utf-8")
    with pytest.raises(GripLabError) as ei:
        run_report(backend="opensim", out=model, model=model)
    assert ei.value.reason is Reason.INVALID_INPUT and model.read_text(encoding="utf-8") == "<x/>"


def test_script_wrapper_runs_with_the_analytic_backend(tmp_path):
    out = tmp_path / "sub" / "s.md"
    done = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "sensitivity_report.py"),
         "--backend", "analytic", "--out", str(out)],
        capture_output=True, text=True, cwd=REPO,
    )
    assert done.returncode == 0, done.stdout + done.stderr
    assert "## Numerical sensitivity" in read(out)


def test_script_wrapper_reports_an_error_with_a_nonzero_exit(tmp_path):
    done = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "sensitivity_report.py"),
         "--backend", "opensim", "--model", str(tmp_path / "nope.osim"), "--out", str(tmp_path / "s.md")],
        capture_output=True, text=True, cwd=REPO,
    )
    assert done.returncode == 2 and "model_not_found" in done.stderr
    assert not (tmp_path / "s.md").exists()


# ------------------------------------------------------------------ real model


@pytest.mark.opensim
@pytest.mark.xdist_group("sensitivity_real")  # one report build, not one per worker
def test_sensitivity_report_on_the_real_model(opensim_text):
    text = opensim_text
    assert "## Numerical sensitivity" in text and "## Physical-assumption sensitivity" in text
    assert "Backend: opensim" in text and "SHA-256" in text and "OpenSim version" in text
    assert "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa" in text
    assert "0.0541966" in text  # the first-case PIP holding torque at the default step
    # pip-dorsal pushes about 14.9 N at the default: the base row, not some other 14.9x row
    assert re.search(r"^\| default \(base\) \| required actuator force \(N\) \| 14\.9\d* \|", text, re.M)
    assert "nan" not in text.lower() and NON_FINITE_WORD.search(text.lower()) is None
    assert "synthetic_fixture" in text


@pytest.mark.opensim
@pytest.mark.xdist_group("sensitivity_real")  # one report build, not one per worker
def test_the_real_models_refined_sweeps_report_their_own_numbers(opensim_text):
    """Values from the report made in one process, before the sweeps had processes of their own."""
    for factor, poses, peak_N in ((2, 38, 339.766), (4, 74, 1442.19)):
        (row,) = (ln for ln in opensim_text.splitlines() if ln.startswith(f"| pose sampling x{factor} | pip-dorsal: peak force"))
        assert float(row.split("|")[3]) == pytest.approx(peak_N, rel=1e-5) and f"{poses} fine" in row


@pytest.mark.opensim
def test_a_refined_sweep_whose_process_fails_stops_the_report(lm, tmp_path, monkeypatch):
    def fail(*args):
        raise RuntimeError("planted worker failure")

    monkeypatch.setattr(sensitivity, "_refinement_pool", lambda: ThreadPoolExecutor(2))
    monkeypatch.setattr(sensitivity, "_fine_run", fail)
    for section in ("_derivative_step_section", "_threshold_sections", "_physical_section"):
        monkeypatch.setattr(sensitivity, section, lambda *args, **kwargs: [])
    with pytest.raises(RuntimeError, match="planted worker failure"):
        run_report(backend="opensim", out=tmp_path / "s.md", model=lm.path)
    assert list(tmp_path.iterdir()) == []


def _press_ctrl_c(monkeypatch, backend, at: int) -> None:
    """Make ``backend`` act as if Ctrl-C were pressed in its ``at``-th pose call."""
    calls, set_pose = [], backend.set_pose

    def pressed(self, *args, **kwargs):
        calls.append(1)
        if len(calls) == at:
            raise KeyboardInterrupt
        return set_pose(self, *args, **kwargs)

    monkeypatch.setattr(backend, "set_pose", pressed)


@pytest.mark.usefixtures("cache_git_identity")
def test_a_report_interrupted_in_any_of_its_runs_is_not_written(tmp_path, monkeypatch):
    real, recorded = sensitivity.run_pipeline, []

    def record(case, backend):
        recorded.append(real(case, backend))
        return recorded[-1]

    monkeypatch.setattr(sensitivity, "run_pipeline", record)
    run_report("analytic", tmp_path / "whole.md")
    assert len(recorded) > 30

    def interrupt(at):
        """Interrupt run ``at`` for real; every other run gives its recorded result, to be quick."""
        runs = iter(range(len(recorded)))

        def run(case, backend):
            i = next(runs)
            if i != at:
                return recorded[i]
            with monkeypatch.context() as patch:
                _press_ctrl_c(patch, type(backend), 1)
                return real(case, backend)

        monkeypatch.setattr(sensitivity, "run_pipeline", run)

    for at in range(len(recorded)):
        interrupt(at)
        with pytest.raises(GripLabError) as stopped:
            run_report("analytic", tmp_path / "part.md")
        assert stopped.value.reason is Reason.CANCELLED
        assert not (tmp_path / "part.md").exists()


@pytest.mark.opensim
def test_an_interrupted_refined_sweep_stops_its_process(lm, monkeypatch):
    from griplab.osim.backend import OpenSimBackend

    _press_ctrl_c(monkeypatch, OpenSimBackend, at=3)
    with pytest.raises(GripLabError) as stopped:
        sensitivity._fine_run(lm.path, sensitivity.load_case(REPO / sensitivity.SWEEP_CASE), 2)
    assert stopped.value.reason is Reason.CANCELLED


@pytest.mark.parametrize("before", [None, "an older report"], ids=["new file", "existing file"])
def test_an_interrupted_write_leaves_the_folder_as_it_was(tmp_path, monkeypatch, before):
    out = tmp_path / "s.md"
    if before is not None:
        out.write_text(before, encoding="utf-8")

    def interrupted_write(path, text, **kwargs):
        with open(path, "w", encoding="utf-8") as f:
            f.write(text[:100])
            raise KeyboardInterrupt

    with monkeypatch.context() as patch:
        patch.setattr(Path, "write_text", interrupted_write)
        with pytest.raises(KeyboardInterrupt):
            run_report("analytic", out)
    assert [(p.name, read(p)) for p in tmp_path.iterdir()] == ([] if before is None else [("s.md", before)])


INTERRUPTED_POOL_SCRIPT = """
import sys, time
from concurrent.futures import ProcessPoolExecutor
from griplab.sensitivity import _refinement_pool

def interrupt(*args):
    raise KeyboardInterrupt

if __name__ == "__main__":
    if sys.argv[1] == "starting":  # after the first process starts, before anything can stop it
        ProcessPoolExecutor._start_executor_manager_thread = interrupt
    with _refinement_pool() as pool:
        pool.submit(time.sleep, 60)
        time.sleep(1)
        interrupt()
"""


@pytest.mark.parametrize("moment", ["starting", "working"])
def test_interrupting_the_report_ends_its_processes_at_once(tmp_path, moment):
    script = tmp_path / "pool.py"
    script.write_text(INTERRUPTED_POOL_SCRIPT, encoding="utf-8")
    done = subprocess.run([sys.executable, str(script), moment], capture_output=True, text=True, timeout=30)
    assert done.returncode != 0 and "KeyboardInterrupt" in done.stderr


POOL_SCRIPT = """
import os, sys, time
from pathlib import Path
from griplab.sensitivity import _refinement_pool

def hold():
    Path(sys.argv[1], str(os.getpid())).touch()
    time.sleep(60)

if __name__ == "__main__":
    with _refinement_pool() as pool:
        for task in [pool.submit(hold), pool.submit(hold)]:
            task.result()
"""


def test_killing_the_report_ends_its_processes(tmp_path):
    script, pids = tmp_path / "pool.py", tmp_path / "pids"
    script.write_text(POOL_SCRIPT, encoding="utf-8")
    pids.mkdir()
    parent = subprocess.Popen([sys.executable, str(script), str(pids)])
    workers: list[int] = []
    try:
        give_up = time.monotonic() + 30
        while len(workers) < 2 and time.monotonic() < give_up:
            time.sleep(0.1)
            workers = [int(p.name) for p in pids.iterdir()]
        assert len(workers) == 2 and parent.pid not in workers  # both busy, in processes of their own
        parent.kill()
        for pid in workers:
            assert_dies(pid, seconds=20)
    finally:
        parent.kill()
        parent.wait()
        for pid in filter(alive, workers):
            os.kill(pid, signal.SIGTERM)


@pytest.mark.xdist_group("sensitivity_real")  # one report build, not one per worker
def test_report_does_not_print_an_absolute_model_path(opensim_text, lm):
    text, model_path = opensim_text, lm.path
    assert ":\\" not in text and "/Users/" not in text
    assert str(Path(model_path).parent) not in text
    assert f"- Model file: `{Path(model_path).name}`" in text
    assert "Model path:" not in text


def test_analytic_report_does_not_print_an_absolute_path(analytic_text):
    assert ":\\" not in analytic_text and "/Users/" not in analytic_text


# ------------------------------------------------------------------ CP5 wording fixes


def test_derivative_step_note_says_it_is_the_check_over_all_demand_coordinates(analytic_text):
    notes = re.findall(r"derivative-step check pass \(([^)]*)\)", analytic_text)
    assert notes
    for note in notes:
        assert "all demand coordinates" in note
        assert "worst element" in note
        assert "largest torque difference" not in note  # it is the element using most of its allowance
        # it names which demand coordinate that worst element is (analytic finger coordinates)
        assert re.search(r"worst element: (MCP2_flex|PIP_flex|DIP_flex);", note), note


def test_derivative_step_note_does_not_claim_the_largest_difference():
    assert "largest torque difference" not in Path(sensitivity.__file__).read_text(encoding="utf-8")


def test_sampling_section_defines_peak_force_and_stroke_separately(analytic_text):
    assert "Peak force is the maximum |force| over every pose" in analytic_text
    assert "stroke is the length range max(L) − min(L)" in analytic_text
    assert "Peak force and stroke are maxima" not in analytic_text


def test_threshold_sections_say_counts_are_per_pose_and_give_the_whole_run_verdict(analytic_text):
    assert "per pose, not the motion-wide verdict" in analytic_text
    lines = re.findall(r"^- (?:residual tolerance|near-zero R threshold) .*$", analytic_text, re.M)
    assert lines
    for line in lines:
        assert re.search(r"motion-wide verdict: (feasible|infeasible|unassessed|unknown)", line), line
    assert re.search(r"Default run .*motion-wide verdict: \w+", analytic_text)


def test_script_help_says_an_existing_out_file_is_overwritten():
    done = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "sensitivity_report.py"), "--help"],
        capture_output=True, text=True, cwd=REPO,
    )
    assert done.returncode == 0
    assert "overwritten" in " ".join(done.stdout.split())


# ------------------------------------------------------------------ repeated runs


def _counting_finger():
    asked = []

    class Counting(PlanarFinger):
        def set_pose(self, values_rad, *, check_range=True):
            asked.append("set_pose")
            return super().set_pose(values_rad, check_range=check_range)

        def point_jacobian(self, body, local, coordinates, step):
            asked.append("jacobian")
            return super().point_jacobian(body, local, coordinates, step)

    return Counting, asked


def _values(node, path=""):
    items = node.items() if isinstance(node, dict) else enumerate(node) if isinstance(node, list) else None
    if items is None:
        return {path: node}
    return {k: v for name, child in items for k, v in _values(child, f"{path}/{name}").items()}


def assert_same_poses(got, expected):
    """Every number within 1e-9, everything else equal."""
    got, expected = _values(to_jsonable(got)), _values(to_jsonable(expected))
    assert got.keys() == expected.keys()
    for path, value in expected.items():
        close = pytest.approx(value, rel=0, abs=1e-9) if isinstance(value, float) else value
        assert got[path] == close, path


def test_a_run_that_repeats_an_earlier_one_asks_the_backend_nothing():
    sweep = parse_case(sensitivity._analytic_sweep_raw())
    stricter = sensitivity._with_tolerances(sweep, residual_Nm=1e-8)
    heavier = sensitivity._with_load(sweep, force_N=tuple(2 * f for f in sweep.load.force_N))
    fresh = [run_pipeline(c, PlanarFinger()) for c in (sweep, stricter, heavier)]
    counting, asked = _counting_finger()
    factory = sensitivity._replaying(counting)
    first = run_pipeline(sweep, factory())
    n_first = len(asked)
    assert n_first > 0
    assert_same_poses(first.poses, fresh[0].poses)
    for case, expected in zip((sweep, stricter, heavier), fresh):
        assert_same_poses(run_pipeline(case, factory()).poses, expected.poses)
    assert len(asked) == n_first


@pytest.mark.parametrize("change", ["attachment", "step"])
def test_a_run_that_departs_from_an_earlier_one_gives_the_backend_every_call(change):
    sweep = parse_case(sensitivity._analytic_sweep_raw())
    other = {
        "attachment": sensitivity._with_attachment(sweep, "B", 0, sensitivity.POSITION_STEP_M),
        "step": sensitivity._with_tolerances(sweep, steps_rad=(2e-4, 1e-4)),
    }[change]
    counting, asked = _counting_finger()
    run_pipeline(other, counting())
    alone = list(asked)
    factory = sensitivity._replaying(counting)
    run_pipeline(sweep, factory())
    asked.clear()
    assert_same_poses(run_pipeline(other, factory()).poses, run_pipeline(other, PlanarFinger()).poses)
    assert asked == alone  # calls made from memory are replayed, never dropped


def test_a_refused_call_is_refused_again_on_replay():
    factory = sensitivity._replaying(PlanarFinger)
    pose = {n: 0.0 for n in PlanarFinger().independent_coordinates()}
    for _ in range(2):
        backend = factory()
        backend.set_pose(pose)
        with pytest.raises(GripLabError) as ei:
            backend.set_pose(dict(pose, PIP_flex=100.0))
        assert ei.value.reason is Reason.INVALID_INPUT
        assert backend.current_pose() == pose


POSE_A, POSE_B = {"PIP_flex": 0.1}, {"PIP_flex": 0.2}


class _Echo:
    """A backend whose every answer names the call it was asked, so a mixed-up answer shows."""

    def __init__(self, asked):
        self.asked = asked

    def __getattr__(self, method):
        def call(*args, **kwargs):
            self.asked.append((method, repr(args), repr(kwargs)))
            return {"answer": self.asked[-1]}

        return call


@pytest.mark.parametrize("method, first, second", [
    ("set_pose", ((POSE_A,), {}), ((POSE_B,), {})),
    ("set_pose", ((POSE_A,), {"check_range": True}), ((POSE_A,), {"check_range": False})),
    ("point_in_ground", (("b1", (0, 0, 0)), {}), (("b2", (0, 0, 0)), {})),
    ("point_in_ground", (("b1", (0, 0, 0)), {}), (("b1", (0, 0, 1)), {})),
    ("vector_to_ground", (("b1", (0, 0, 1)), {}), (("b2", (0, 0, 1)), {})),
    ("vector_to_ground", (("b1", (0, 0, 1)), {}), (("b1", (0, 0, 2)), {})),
    ("point_jacobian", (("b1", (0, 0, 0), ("c1",), 1e-5), {}), (("b2", (0, 0, 0), ("c1",), 1e-5), {})),
    ("point_jacobian", (("b1", (0, 0, 0), ("c1",), 1e-5), {}), (("b1", (0, 0, 1), ("c1",), 1e-5), {})),
    ("point_jacobian", (("b1", (0, 0, 0), ("c1",), 1e-5), {}), (("b1", (0, 0, 0), ("c2",), 1e-5), {})),
    ("point_jacobian", (("b1", (0, 0, 0), ("c1",), 1e-5), {}), (("b1", (0, 0, 0), ("c1",), 5e-6), {})),
])
def test_a_call_that_differs_in_one_argument_is_never_answered_from_memory(method, first, second):
    asked = []
    factory = sensitivity._replaying(lambda: _Echo(asked))
    answers = [getattr(factory(), method)(*args, **kwargs) for args, kwargs in (first, second, first)]
    assert len(asked) == 2 and answers[0] != answers[1] and answers[2] == answers[0]


def test_nothing_is_answered_from_memory_after_an_error():
    class Refusing(_Echo):
        def vector_to_ground(self, frame, vec):
            raise GripLabError(Reason.INVALID_INPUT, "refused")

    asked = []
    factory = sensitivity._replaying(lambda: Refusing(asked))
    first, second = factory(), factory()
    first.current_pose()
    first.point_in_ground("b1", (0, 0, 0))
    second.current_pose()
    with pytest.raises(GripLabError):
        second.vector_to_ground("b1", (0, 0, 1))
    second.point_in_ground("b1", (0, 0, 0))  # the same call, but no longer the same history
    assert [method for method, *_ in asked].count("point_in_ground") == 2


def test_every_derivative_step_row_is_a_fresh_run(tmp_path, monkeypatch):
    runs, section, run = [], sensitivity._derivative_step_section, sensitivity.run_pipeline

    def recorded_section(*args):
        with monkeypatch.context() as patch:
            patch.setattr(sensitivity, "run_pipeline", lambda case, backend: runs.append((case, backend)) or run(case, backend))
            return section(*args)

    monkeypatch.setattr(sensitivity, "_derivative_step_section", recorded_section)
    run_report(backend="analytic", out=tmp_path / "s.md")
    assert [case.tolerances.steps_rad for case, _ in runs] == [(2 * s, s) for s in sensitivity.DERIVATIVE_STEPS_RAD]
    assert (1e-5, 5e-6) in [case.tolerances.steps_rad for case, _ in runs]  # the default pair is run again too
    assert all(type(backend) is PlanarFinger for _, backend in runs)  # not one that answers from memory
    assert len({id(backend) for _, backend in runs}) == len(runs)


def test_changing_an_answer_does_not_change_what_is_remembered():
    factory = sensitivity._replaying(lambda: _Echo([]))
    factory().current_pose()["answer"] = "changed by the caller"
    assert factory().current_pose()["answer"] != "changed by the caller"


def test_a_replayed_run_refuses_a_method_it_does_not_remember():
    backend = sensitivity._replaying(PlanarFinger)()
    with pytest.raises(AttributeError):  # the wrapped backend may not stand at the current pose
        backend.analytic_point_jacobian("Iphalanx3", (0, 0, 0), ["PIP_flex"])


def test_changing_an_argument_after_the_call_does_not_change_the_call():
    factory = sensitivity._replaying(PlanarFinger)
    factory().point_jacobian("Iphalanx2", (0, 0, 0), ["PIP_flex"], 1e-5)
    backend, names = factory(), ["PIP_flex"]
    backend.point_jacobian("Iphalanx2", (0, 0, 0), names, 1e-5)
    names[0] = "changed by the caller"
    assert backend.current_pose() == PlanarFinger().current_pose()


def test_a_replayed_run_goes_back_to_the_state_it_saved():
    factory = sensitivity._replaying(PlanarFinger)
    zero = {n: 0.0 for n in PlanarFinger().independent_coordinates()}
    poses = [dict(zero, PIP_flex=0.1), dict(zero, PIP_flex=0.2)]
    for back_to in (0, 1, 0):
        backend, states = factory(), []
        for pose in poses:
            backend.set_pose(pose)
            states.append(backend.save_state())
        backend.restore_state(states[back_to])
        assert backend.current_pose() == poses[back_to]
