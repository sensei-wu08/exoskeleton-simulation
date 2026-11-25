"""M0: the first-case reference holding torques reproduced from standalone OpenSim (G3.3, G11.3)."""
import pytest

from griplab.core.demand import compute_demand
from griplab.core.states import Outcome, Source
from griplab.reference import compare_to_reference, load_reference, reference_applies

pytestmark = pytest.mark.opensim


def test_first_case_reproduced_on_local_model(fresh_backend, first_case):
    # A fresh backend on a fresh model copy: results are bit-exact per call sequence but can
    # differ ~3e-11 N·m with call history, so the shared session backend is not used here.
    ref = load_reference()
    pose = first_case.poses[0]
    assert reference_applies(first_case, pose, ref, Source.COMPUTED)
    fresh_backend.set_pose(pose.values_rad)
    d = compute_demand(fresh_backend, first_case.load, first_case.scope, first_case.tolerances)
    chk = compare_to_reference(d, ref)
    print(f"reference max abs diff: {chk.value!r} N·m")
    assert chk.outcome is Outcome.PASS and chk.value <= 1e-9
    assert d.assistance_Nm == pytest.approx((0.05419663648975614,), abs=1e-9)
