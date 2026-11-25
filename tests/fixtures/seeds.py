"""Shared test seeds. Numbers live in case files; this module only reads or names them.

Tasks 15 and 19 add the real-model dorsal seeds (PIP_DORSAL, DIP_DORSAL, MCP_DORSAL and the
`seed_candidate` alias), built from cases/first_case_pip_synthetic.json and
cases/first_case_coupled_synthetic.json once those files exist.
"""
from pathlib import Path

from griplab.core.case import Hardware, load_case

_FIXTURES = Path(__file__).resolve().parent

COORDS3 = ("MCP2_flex", "PIP_flex", "DIP_flex")

# Placeholder hardware profile synthetic-actuator-v0 (plan Global Constraints), internal units.
SYN = Hardware(
    id="synthetic-actuator-v0",
    max_push_N=20.0,
    max_pull_N=20.0,
    min_length_m=0.020,
    max_length_m=0.070,
    stroke_m=0.050,
    speed_m_per_s=None,
    source="synthetic_test_only",
)

# The analytic fixture's only candidate ("planar-1").
PLANAR_1 = load_case(_FIXTURES / "analytic_case.json").candidates[0]
