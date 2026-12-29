"""Sampling sensitivity: does a finer pose step change the answer? (G8.7)"""
import copy
import json

import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.compare import peak_force_N
from griplab.core.states import GripLabError, Reason
from griplab.sensitivity import sampling_sensitivity
from fixtures.planar import planar_sweep_raw, raw_analytic


def test_sensitivity_detects_missed_peak():
    # Flip fixture: R_PIP crosses zero near 32 deg, so |f| = tau/|R| peaks sharply
    # there. A 5 deg grid never lands near the crossing; 2.5 deg lands closer and sees more.
    case = parse_case(planar_sweep_raw())
    s = sampling_sensitivity(case, PlanarFinger, factor=2)
    d = s.changes["planar-1"]
    assert d["peak_force_change_N"] > 0
    assert peak_force_N(s.fine.summaries[0]) > peak_force_N(s.coarse.summaries[0])
    assert s.factor == 2 and s.n_coarse_poses == 20 and s.n_fine_poses == 38  # 19 and 37 grid points + ref
    # the fine flip (32.5 deg) is the coarse flip (35 deg) seen more closely: not a new crossing
    assert s.coarse.summaries[0].direction_changes == ("grid-0008",)
    assert s.fine.summaries[0].direction_changes == ("grid-0014",)
    assert d["new_direction_change_poses"] == ()
    assert "discrete samples" in s.note


def test_sensitivity_refines_the_case_without_touching_it():
    case = parse_case(planar_sweep_raw())
    before = copy.deepcopy(case.raw)
    sampling_sensitivity(case, PlanarFinger, factor=2)
    assert case.raw == before
    assert case.pose_range["vary"]["PIP_flex"]["step"] == 5


def test_sensitivity_uses_a_fresh_backend_per_run():
    made = []

    def factory():
        made.append(PlanarFinger())
        return made[-1]

    sampling_sensitivity(parse_case(planar_sweep_raw()), factory, factor=2)
    assert len(made) == 2 and made[0] is not made[1]


def test_sensitivity_needs_a_pose_range():
    with pytest.raises(GripLabError) as ei:
        sampling_sensitivity(parse_case(raw_analytic()), PlanarFinger, factor=2)
    assert ei.value.reason is Reason.MISSING_FIELD and ei.value.field == "pose_range"


def test_sensitivity_rejects_a_bad_factor_before_running():
    made = []
    with pytest.raises(GripLabError) as ei:
        sampling_sensitivity(parse_case(planar_sweep_raw()), lambda: made.append(1), factor=0)
    assert ei.value.reason is Reason.INVALID_INPUT and made == []


def test_sensitivity_result_is_plain_data():
    s = sampling_sensitivity(parse_case(planar_sweep_raw()), PlanarFinger, factor=2)
    # plain JSON data: no enum, no NaN, nothing that needs default=str (tuples become lists)
    text = json.dumps(s.changes, allow_nan=False)
    assert set(json.loads(text)) == set(s.changes) == {"planar-1"}
    assert json.loads(text) == json.loads(json.dumps(s.changes))


def test_refined_case_resolves_a_relative_model_path_like_the_coarse_case(tmp_path):
    raw = planar_sweep_raw()
    raw["model"]["path"] = "wrist.osim"  # relative: resolved against the case file's directory
    case = parse_case(raw, base_dir=tmp_path)
    assert case.model.path == str((tmp_path / "wrist.osim").resolve())
    s = sampling_sensitivity(case, PlanarFinger, factor=2)
    assert s.fine.case.model.path == s.coarse.case.model.path == case.model.path
    assert s.fine.case.model == case.model


@pytest.mark.parametrize("interrupted", [0, 1], ids=["first sweep", "refined sweep"])
def test_an_interrupted_sweep_is_never_compared(interrupted):
    class Interrupted(PlanarFinger):
        def set_pose(self, values_rad, *, check_range=True):
            raise KeyboardInterrupt

    backends = [PlanarFinger(), PlanarFinger()]
    backends[interrupted] = Interrupted()
    with pytest.raises(GripLabError) as stopped:
        sampling_sensitivity(parse_case(planar_sweep_raw()), iter(backends).__next__, factor=2)
    assert stopped.value.reason is Reason.CANCELLED
