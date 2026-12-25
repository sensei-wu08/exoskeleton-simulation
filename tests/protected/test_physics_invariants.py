"""Physics invariants of the pure core, checked on many random cases (Hypothesis).

Protected: a change here changes what the project promises. Each property holds for the exact
static equations, so a failure means a solver, sign or frame change, never an unlucky sample.
Everything runs on the analytic `PlanarFinger`; no OpenSim and no model are needed.
"""

import subprocess
import sys
from dataclasses import replace

import numpy as np
import pytest

from griplab import REPO_ROOT
from griplab.core.analytic import PlanarFinger
from griplab.core.case import Tolerances, load_case
from griplab.core.demand import compute_demand
from griplab.core.solver1d import solve_single_joint
from griplab.core.states import Feasibility

hypothesis = pytest.importorskip("hypothesis")
given, st = hypothesis.given, hypothesis.strategies

CASE = load_case(REPO_ROOT / "tests" / "fixtures" / "analytic_case.json")
TOL = Tolerances()
COORDS = ("MCP2_flex", "PIP_flex", "DIP_flex")

# Joint angles inside every coordinate's range, forces of a fingertip load, points within a link.
poses = st.tuples(*[st.floats(0.0, 1.5) for _ in COORDS]).map(lambda q: dict(zip(COORDS, q, strict=True)))
forces = st.tuples(*[st.floats(-50.0, 50.0) for _ in range(3)])
points = st.tuples(*[st.floats(-0.03, 0.03) for _ in range(3)])
frames = st.sampled_from(["ground", "Iphalanx3"])
torques = st.floats(0.001, 5.0) | st.floats(-5.0, -0.001)
leverages = st.floats(0.001, 0.05) | st.floats(-0.05, -0.001)


def holding(pose, force, point, frame="ground", body="Iphalanx3"):
    """Holding torques (N·m) in COORDS order for a point load on the planar finger."""
    finger = PlanarFinger()
    finger.set_pose(pose)
    load = replace(CASE.load, body=body, point_local_m=point, force_N=force, force_frame=frame)
    return np.array(compute_demand(finger, load, CASE.scope, CASE.tolerances).holding_Nm)


def solve(tau, leverage, direction="both"):
    return solve_single_joint(tau, leverage, direction, TOL, "PIP_flex", "ideal")


@given(poses, forces, points, frames, st.floats(0.01, 20.0))
def test_holding_torque_scales_linearly_with_the_load(pose, force, point, frame, k):
    scaled = holding(pose, tuple(k * f for f in force), point, frame)
    np.testing.assert_allclose(scaled, k * holding(pose, force, point, frame), rtol=0, atol=1e-9)


@given(poses, points, frames)
def test_zero_load_needs_zero_holding_torque(pose, point, frame):
    np.testing.assert_array_equal(holding(pose, (0.0, 0.0, 0.0), point, frame), np.zeros(3))


@given(poses, forces, points, frames)
def test_reversing_the_load_reverses_every_torque(pose, force, point, frame):
    reversed_load = holding(pose, tuple(-f for f in force), point, frame)
    np.testing.assert_allclose(reversed_load, -holding(pose, force, point, frame), rtol=0, atol=1e-12)


@given(poses, forces, forces, points)
def test_torques_of_two_loads_add_up(pose, first, second, point):
    both = holding(pose, tuple(np.add(first, second)), point)
    apart = holding(pose, first, point) + holding(pose, second, point)
    np.testing.assert_allclose(both, apart, rtol=0, atol=1e-9)


@given(poses, forces, points)
def test_holding_torque_matches_the_exact_moment_about_each_joint(pose, force, point):
    finger = PlanarFinger()
    finger.set_pose(pose)
    exact = -finger.analytic_point_jacobian("Iphalanx3", point, COORDS) @ np.array(force)
    np.testing.assert_allclose(holding(pose, force, point), exact, rtol=0, atol=1e-7)


@given(poses, forces, points)
def test_a_load_on_the_proximal_phalanx_never_loads_the_distal_joints(pose, force, point):
    np.testing.assert_array_equal(holding(pose, force, point, body="Iphalanx1")[1:], np.zeros(2))


@given(poses, forces, points)
def test_a_body_frame_load_turns_with_the_finger(pose, force, point):
    turn = sum(pose.values())  # the distal phalanx has turned by all three joint angles
    fx, fy, fz = force
    c, s = np.cos(turn), np.sin(turn)
    in_ground = holding(pose, (c * fx - s * fy, s * fx + c * fy, fz), point)
    np.testing.assert_allclose(holding(pose, force, point, "Iphalanx3"), in_ground, rtol=0, atol=1e-9)


@given(torques, leverages, st.floats(0.1, 10.0))
def test_actuator_force_scales_linearly_with_the_demand(tau, leverage, k):
    hypothesis.assume(abs(k * tau) > TOL.residual_Nm)
    assert solve(k * tau, leverage).force_N == pytest.approx(k * solve(tau, leverage).force_N, rel=1e-12)


@given(torques, leverages)
def test_a_feasible_force_balances_the_demand(tau, leverage):
    solution = solve(tau, leverage)
    assert solution.feasibility is Feasibility.FEASIBLE
    assert leverage * solution.force_N == pytest.approx(tau, abs=TOL.residual_Nm)
    assert solution.residual_Nm == pytest.approx(0.0, abs=TOL.residual_Nm)
    assert solution.direction == ("push" if solution.force_N > 0 else "pull")


@given(torques, leverages)
def test_a_forbidden_direction_reports_the_full_force_and_is_infeasible(tau, leverage):
    free = solve(tau, leverage)
    forbidden = solve(tau, leverage, "pull" if free.direction == "push" else "push")
    assert forbidden.feasibility is Feasibility.INFEASIBLE
    assert forbidden.force_N == free.force_N  # never clamped
    assert (forbidden.produced_Nm, forbidden.residual_Nm) == (0.0, tau)


def test_core_imports_neither_opensim_nor_the_osim_layer():
    """Import every core module in a clean interpreter and look at what came with it."""
    code = (
        "import importlib, pkgutil, sys, griplab.core as core\n"
        "for m in pkgutil.iter_modules(core.__path__): importlib.import_module('griplab.core.' + m.name)\n"
        "assert 'griplab.core.solver1d' in sys.modules\n"
        "print([m for m in sys.modules if m.split('.')[0] == 'opensim' or m.startswith('griplab.osim')])\n"
    )
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=False)
    assert (done.returncode, done.stdout.strip()) == (0, "[]"), done.stderr
