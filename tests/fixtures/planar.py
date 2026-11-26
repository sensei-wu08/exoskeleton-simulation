"""The analytic planar-finger fixtures shared by the sweep and comparison tests."""
import copy
import json
from pathlib import Path

ANALYTIC = Path(__file__).resolve().parent / "analytic_case.json"
FLIP_GRID = {"base": "ref", "mode": "independent_grid",
             "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}}


def raw_analytic() -> dict:
    return json.loads(ANALYTIC.read_text(encoding="utf-8"))


def planar_sweep_raw(hardware=None, pose_range=None) -> dict:
    """Planar finger; A on Iphalanx1 (0.025, -0.010), B on Iphalanx2 (0.02, -0.002); PIP 0..90 by 5.

    R_PIP crosses zero near 32 deg, so the force |tau/R| peaks sharply there and flips direction.
    """
    raw = raw_analytic()
    raw["candidates"][0]["a"]["point_local"] = [0.025, -0.010, 0.0]
    raw["candidates"][0]["b"]["point_local"] = [0.02, -0.002, 0.0]
    raw["hardware"] = hardware
    raw["pose_range"] = pose_range or copy.deepcopy(FLIP_GRID)
    return raw
