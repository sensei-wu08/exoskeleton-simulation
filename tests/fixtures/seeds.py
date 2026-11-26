"""Shared test seeds. The analytic planar candidate is read from analytic_case.json; the
synthetic hardware and the real-model dorsal mounts are defined here (see below).

The real-model dorsal seeds (PIP_DORSAL, DIP_DORSAL, MCP_DORSAL and the `seed_candidate`
alias) are built here from the plan's Global Constraints numbers (metres, dorsal = local -x
on this model, probed 25 Nov, all synthetic_fixture placeholders) because their case files do
not exist yet. PIP_DORSAL now also lives, unchanged, in cases/first_case_pip_synthetic.json
(test_seeds.py checks the two agree exactly). MCP_DORSAL, PIP_DORSAL and DIP_DORSAL also live,
unchanged, in cases/first_case_coupled_synthetic.json (test_coupled_pipeline.py checks that).
"""
from pathlib import Path

from griplab.core.case import Attachment, Candidate, Hardware, load_case
from griplab.core.states import Source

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


def _seed(cid, a_body, a_pt, b_body, b_pt) -> Candidate:
    return Candidate(
        id=cid,
        a=Attachment(a_body, a_pt),
        b=Attachment(b_body, b_pt),
        allowed_direction="both",
        source=Source.SYNTHETIC_FIXTURE,
    )


# Placeholder dorsal mounts on the real Wrist_Model (plan Global Constraints).
PIP_DORSAL = _seed(
    "pip-dorsal", "Iphalanx1", (-0.0095, -0.030, 0.008), "Iphalanx2", (-0.010, -0.012, 0.0)
)
DIP_DORSAL = _seed(
    "dip-dorsal", "Iphalanx2", (-0.008, -0.018, 0.004), "Iphalanx3", (-0.006, -0.008, 0.0)
)
MCP_DORSAL = _seed(
    "mcp-dorsal", "metacarpal2", (-0.014, -0.050, 0.045), "Iphalanx1", (-0.010, -0.015, 0.008)
)

seed_candidate = PIP_DORSAL
