"""Analytic planar three-link finger (synthetic fixture backend, no opensim)."""
import math

import numpy as np
import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.backend import KinematicsBackend
from griplab.core.states import GripLabError, Reason, Source

NAMES = ["MCP2_flex", "PIP_flex", "DIP_flex"]


def test_source_is_synthetic_fixture_and_satisfies_protocol():
    f = PlanarFinger()
    assert f.source is Source.SYNTHETIC_FIXTURE
    assert isinstance(f, KinematicsBackend)


def test_structure_and_ranges():
    f = PlanarFinger()
    assert f.independent_coordinates() == tuple(NAMES)
    assert f.body_names() == ("metacarpal2", "Iphalanx1", "Iphalanx2", "Iphalanx3")
    assert f.has_body("Iphalanx2") and not f.has_body("ground") and not f.has_body("iphalanx2")
    assert f.coordinate_range("MCP2_flex") == pytest.approx((math.radians(-10), math.radians(90)))
    assert f.coordinate_range("PIP_flex") == pytest.approx((math.radians(-5), math.radians(90)))
    assert f.coordinate_range("DIP_flex") == pytest.approx((math.radians(-5), math.radians(90)))
    with pytest.raises(GripLabError) as e:
        f.coordinate_range("nope")
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND


def test_planar_point_and_vector_transform():  # point translates, vector only rotates
    f = PlanarFinger(); f.set_pose({"MCP2_flex": math.pi/2, "PIP_flex": 0.0, "DIP_flex": 0.0})
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert f.point_in_ground("Iphalanx1", (0.01, 0, 0)) == pytest.approx([0, 0.01, 0], abs=1e-9)
    assert f.vector_to_ground("Iphalanx1", (1, 0, 0)) == pytest.approx([0, 1, 0], abs=1e-9)
    assert f.point_in_ground("Iphalanx2", (0, 0, 0)) == pytest.approx([0, 0.045, 0], abs=1e-9)


def test_ground_frame_is_identity_and_metacarpal_fixed():
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.4, "PIP_flex": 0.1, "DIP_flex": 0.2})
    assert f.point_in_ground("ground", (0.1, 0.2, 0.3)).tolist() == [0.1, 0.2, 0.3]
    assert f.vector_to_ground("ground", (1, 2, 3)).tolist() == [1, 2, 3]
    assert f.point_in_ground("metacarpal2", (0.1, 0.2, 0.3)) == pytest.approx([0.1, 0.2, 0.3])


def test_cumulative_rotation_and_joint_positions():
    f = PlanarFinger(); a, b = 0.3, 0.5
    f.set_pose({"MCP2_flex": a, "PIP_flex": b, "DIP_flex": 0.0})
    p2 = np.array([0.045*math.cos(a), 0.045*math.sin(a), 0])
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert f.point_in_ground("Iphalanx2", (0, 0, 0)) == pytest.approx(p2, abs=1e-9)
    p3 = p2 + 0.025*np.array([math.cos(a+b), math.sin(a+b), 0])
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert f.point_in_ground("Iphalanx3", (0, 0, 0)) == pytest.approx(p3, abs=1e-9)
    assert f.vector_to_ground("Iphalanx3", (1, 0, 0)) == pytest.approx([math.cos(a+b), math.sin(a+b), 0])


def test_numeric_jacobian_matches_analytic():
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2})
    num = f.point_jacobian("Iphalanx3", (0.01, 0.002, 0), ["MCP2_flex", "PIP_flex", "DIP_flex"], 5e-6)
    assert num.shape == (3, 3)
    assert num == pytest.approx(f.analytic_point_jacobian("Iphalanx3", (0.01, 0.002, 0), ["MCP2_flex", "PIP_flex", "DIP_flex"]), abs=1e-9)


def test_distal_coordinates_do_not_move_proximal_bodies():
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2})
    J = f.point_jacobian("Iphalanx1", (0.01, 0, 0), NAMES, 5e-6)
    assert J[0].any() and not J[1].any() and not J[2].any()
    Ja = f.analytic_point_jacobian("Iphalanx1", (0.01, 0, 0), NAMES)
    assert not Ja[1].any() and not Ja[2].any()
    assert not f.point_jacobian("metacarpal2", (0.01, 0, 0), NAMES, 5e-6).any()


def test_pose_restored_and_order_independent():
    f = PlanarFinger(); pose = {"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2}; f.set_pose(pose)
    a = f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5)
    f.point_jacobian("Iphalanx2", (0.0, 0, 0), ["MCP2_flex"], 1e-5)
    assert f.current_pose() == pose
    assert f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5) == pytest.approx(a, abs=0)


def test_pose_restored_after_failure_mid_perturbation():
    class Flaky(PlanarFinger):
        calls = 0

        def point_in_ground(self, body, local):
            Flaky.calls += 1
            if Flaky.calls == 2:
                raise RuntimeError("boom")
            return super().point_in_ground(body, local)

    f = Flaky(); pose = {"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2}; f.set_pose(pose)
    with pytest.raises(RuntimeError):
        f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5)
    assert Flaky.calls == 2          # the failure really happened after the first perturbation
    assert f.current_pose() == pose


def test_jacobian_to_ground_is_zero():
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2})
    assert not f.point_jacobian("ground", (0.01, 0, 0), NAMES, 5e-6).any()
    assert not f.analytic_point_jacobian("ground", (0.01, 0, 0), NAMES).any()


def test_analytic_jacobian_rejects_unknown_body_or_coordinate_and_duplicates():
    f = PlanarFinger()
    with pytest.raises(GripLabError) as e:
        f.analytic_point_jacobian("nope", (0, 0, 0), ["PIP_flex"])
    assert e.value.reason is Reason.BODY_NOT_FOUND
    with pytest.raises(GripLabError) as e:
        f.analytic_point_jacobian("Iphalanx1", (0, 0, 0), ["nope"])
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    for fn in (f.analytic_point_jacobian, lambda b, l, c: f.point_jacobian(b, l, c, 1e-5)):
        with pytest.raises(GripLabError) as e:
            fn("Iphalanx1", (0, 0, 0), ["PIP_flex", "PIP_flex"])
        assert e.value.reason is Reason.INVALID_INPUT


def test_set_pose_non_numeric_is_invalid_input_and_finiteness_checked_before_range():
    f = PlanarFinger()
    with pytest.raises(GripLabError) as e:
        f.set_pose({"MCP2_flex": 0, "PIP_flex": "abc", "DIP_flex": 0})
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "PIP_flex"
    with pytest.raises(GripLabError) as e:
        f.set_pose({"MCP2_flex": 0, "PIP_flex": None, "DIP_flex": 0})
    assert e.value.reason is Reason.INVALID_INPUT
    # out-of-range MCP listed before a NaN DIP: the NaN is still reported as NON_FINITE
    with pytest.raises(GripLabError) as e:
        f.set_pose({"MCP2_flex": 5.0, "PIP_flex": 0, "DIP_flex": float("nan")})
    assert e.value.reason is Reason.NON_FINITE


def test_constructor_validates_lengths():
    for bad in ((0.045, 0.025), (0.045, 0.025, 0.0), (0.045, -0.025, 0.02),
                (0.045, float("nan"), 0.02), (0.045, float("inf"), 0.02), (0.045, "x", 0.02)):
        with pytest.raises(GripLabError) as e:
            PlanarFinger(bad)
        assert e.value.reason is Reason.INVALID_INPUT
    PlanarFinger((0.05, 0.03, 0.02))


def test_jacobian_at_range_limit():   # PIP exactly 90° (the range max): perturbation must not be rejected
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.0, "PIP_flex": math.radians(90), "DIP_flex": 0.0})
    J = f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5)
    assert np.all(np.isfinite(J))
    assert f.current_pose()["PIP_flex"] == math.radians(90)


def test_jacobian_unknown_body_or_coordinate():
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0})
    with pytest.raises(GripLabError) as e:
        f.point_jacobian("nope", (0, 0, 0), ["PIP_flex"], 1e-5)
    assert e.value.reason is Reason.BODY_NOT_FOUND
    with pytest.raises(GripLabError) as e:
        f.point_jacobian("Iphalanx1", (0, 0, 0), ["PIP_flexx"], 1e-5)
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND


def test_unknown_body_is_body_not_found():
    with pytest.raises(GripLabError) as e:
        PlanarFinger().point_in_ground("iphalanx1", (0, 0, 0))
    assert e.value.reason is Reason.BODY_NOT_FOUND and "Iphalanx1" in str(e.value)
    with pytest.raises(GripLabError) as e:
        PlanarFinger().vector_to_ground("iphalanx1", (1, 0, 0))
    assert e.value.reason is Reason.BODY_NOT_FOUND and "Iphalanx1" in str(e.value)


def test_out_of_range_and_missing_coordinate():   # Review Focus 1 & 2 (analytic)
    f = PlanarFinger()
    with pytest.raises(GripLabError) as e:
        f.set_pose({"MCP2_flex": 0, "PIP_flex": math.radians(120), "DIP_flex": 0})
    assert e.value.reason is Reason.INVALID_INPUT and "PIP_flex" in str(e.value)
    with pytest.raises(GripLabError) as e:
        f.set_pose({"MCP2_flex": 0, "PIP_flex": 0})
    assert e.value.reason is Reason.MISSING_FIELD and e.value.field == "DIP_flex"


def test_out_of_range_message_format():
    with pytest.raises(GripLabError) as e:
        PlanarFinger().set_pose({"MCP2_flex": 0, "PIP_flex": math.radians(120), "DIP_flex": 0})
    assert str(e.value) == "PIP_flex=120° outside [-5°, 90°]"


def test_unknown_coordinate_in_set_pose():
    with pytest.raises(GripLabError) as e:
        PlanarFinger().set_pose({"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 0, "wrist_flex": 0})
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND


def test_range_edges_accepted_and_slightly_beyond_rejected():
    f = PlanarFinger()
    f.set_pose({"MCP2_flex": 0, "PIP_flex": math.radians(-5), "DIP_flex": math.radians(90)})
    f.set_pose({"MCP2_flex": math.radians(-10), "PIP_flex": math.radians(90), "DIP_flex": 0})
    for edge in (math.radians(90) + 1e-5, math.radians(-5) - 1e-5):
        with pytest.raises(GripLabError) as e:
            f.set_pose({"MCP2_flex": 0.0, "PIP_flex": edge, "DIP_flex": 0.0})
        assert e.value.reason is Reason.INVALID_INPUT


def test_check_range_false_accepts_perturbation_and_failed_set_pose_leaves_pose():
    f = PlanarFinger(); good = {"MCP2_flex": 0.1, "PIP_flex": 0.2, "DIP_flex": 0.3}; f.set_pose(good)
    actual = f.set_pose({"MCP2_flex": 0.0, "PIP_flex": math.radians(90) + 1e-5, "DIP_flex": 0.0}, check_range=False)
    assert actual["PIP_flex"] == math.radians(90) + 1e-5
    f.set_pose(good)
    with pytest.raises(GripLabError):
        f.set_pose({"MCP2_flex": 0.0, "PIP_flex": math.radians(120), "DIP_flex": 0.0})
    assert f.current_pose() == good


def test_set_pose_returns_readback_and_rejects_non_finite():
    f = PlanarFinger(); pose = {"MCP2_flex": 0.1, "PIP_flex": 0.2, "DIP_flex": 0.3}
    assert f.set_pose(pose) == pose
    for check_range in (True, False):
        with pytest.raises(GripLabError) as e:
            f.set_pose({**pose, "PIP_flex": float("nan")}, check_range=check_range)
        assert e.value.reason is Reason.NON_FINITE


_BAD_SHAPE = [(1.0, 2.0), (1.0, 2.0, 3.0, 4.0), ("a", "b", "c"), None,
              ((1.0, 2.0), (3.0, 4.0), (5.0, 6.0))]
_NON_FINITE = [(0.0, float("nan"), 0.0), (0.0, float("inf"), 0.0)]
# (vector, expected reason): wrong shape / non-numeric is INVALID_INPUT, NaN/inf is NON_FINITE
_BAD_VECTORS = [(v, Reason.INVALID_INPUT) for v in _BAD_SHAPE] + [(v, Reason.NON_FINITE) for v in _NON_FINITE]


@pytest.fixture
def posed_finger():
    f = PlanarFinger()
    f.set_pose({"MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0})
    return f


@pytest.mark.parametrize("bad, reason", _BAD_VECTORS)
@pytest.mark.parametrize("body", ["Iphalanx1", "ground"])
def test_point_in_ground_rejects_malformed_vector(posed_finger, bad, reason, body):
    with pytest.raises(GripLabError) as e:
        posed_finger.point_in_ground(body, bad)
    assert e.value.reason is reason
    assert "local" in str(e.value)


@pytest.mark.parametrize("bad, reason", _BAD_VECTORS)
@pytest.mark.parametrize("frame", ["Iphalanx1", "ground"])
def test_vector_to_ground_rejects_malformed_vector(posed_finger, bad, reason, frame):
    with pytest.raises(GripLabError) as e:
        posed_finger.vector_to_ground(frame, bad)
    assert e.value.reason is reason
    assert "vec" in str(e.value)


@pytest.mark.parametrize("bad, reason", _BAD_VECTORS)
def test_jacobians_reject_malformed_local(posed_finger, bad, reason):
    with pytest.raises(GripLabError) as e:
        posed_finger.point_jacobian("Iphalanx3", bad, ["PIP_flex"], 1e-5)
    assert e.value.reason is reason
    with pytest.raises(GripLabError) as e:
        posed_finger.analytic_point_jacobian("Iphalanx3", bad, ["PIP_flex"])
    assert e.value.reason is reason


def test_jacobian_malformed_local_leaves_pose_unchanged(posed_finger):
    before = posed_finger.current_pose()
    with pytest.raises(GripLabError):
        posed_finger.point_jacobian("Iphalanx3", (1.0, 2.0), ["PIP_flex"], 1e-5)
    assert posed_finger.current_pose() == before


def test_well_formed_list_and_array_vectors_still_work(posed_finger):
    a = posed_finger.point_in_ground("Iphalanx1", [0.01, 0.0, 0.0])
    b = posed_finger.point_in_ground("Iphalanx1", np.array([0.01, 0.0, 0.0]))
    assert np.allclose(a, b)


def test_save_and_restore_state_is_exact():
    f = PlanarFinger(); pose = {"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2}; f.set_pose(pose)
    saved = f.save_state()
    f.set_pose({"MCP2_flex": 0.1, "PIP_flex": 0.2, "DIP_flex": 0.3})
    f.restore_state(saved)
    assert f.current_pose() == pose
    saved["PIP_flex"] = 9.0  # changing the saved copy after the restore must not reach the backend
    assert f.current_pose() == pose
    mutated = {"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2}
    f.restore_state(mutated)
    mutated["PIP_flex"] = 9.0  # nor a change to the dict that was handed to restore_state
    assert f.current_pose() == pose
