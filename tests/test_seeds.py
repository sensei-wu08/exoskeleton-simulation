"""tests/fixtures/seeds.py agrees with the case files it summarises."""
from pathlib import Path

import pytest

from fixtures.seeds import COORDS3, PLANAR_1, SYN
from griplab.core.case import load_case

FIXTURES = Path(__file__).resolve().parent / "fixtures"


def test_seeds_match_the_analytic_fixture():
    case = load_case(FIXTURES / "analytic_case.json")
    assert case.hardware.id == SYN.id and case.hardware.source == SYN.source
    for f in ("max_push_N", "max_pull_N", "min_length_m", "max_length_m", "stroke_m"):
        assert getattr(case.hardware, f) == pytest.approx(getattr(SYN, f), abs=1e-15)
    assert case.hardware.speed_m_per_s is None and SYN.speed_m_per_s is None
    assert PLANAR_1.id == "planar-1" and PLANAR_1 == case.candidates[0]
    assert COORDS3 == tuple(case.scope.demand_coordinates)
