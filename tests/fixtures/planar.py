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


# Both ends at the PIP joint: A at the distal end of Iphalanx1, B at the origin of Iphalanx2.
COINCIDENT_A_LOCAL = (0.045, 0.0, 0.0)
COINCIDENT_B_LOCAL = (0.0, 0.0, 0.0)


def make_endpoints_coincident(raw: dict) -> dict:
    """Put both ends of the first candidate at the PIP joint (A at the distal end of Iphalanx1,
    B at the origin of Iphalanx2). L = 0, so the direction is undefined: COINCIDENT_ENDPOINTS,
    a per-candidate error that is found at the pose (it is not an input error), at every pose.
    """
    raw["candidates"][0]["a"]["point_local"] = list(COINCIDENT_A_LOCAL)
    raw["candidates"][0]["b"]["point_local"] = list(COINCIDENT_B_LOCAL)
    return raw


def sweep_raw(pose_range=None, hardware="keep", poses=None) -> dict:
    """The analytic case with a pose_range (base 'ref'), for expansion through parse_case."""
    raw = raw_analytic()
    if pose_range is not None:
        raw["pose_range"] = copy.deepcopy(pose_range)
    if hardware != "keep":
        raw["hardware"] = hardware
    if poses is not None:
        raw["poses"] = poses
    return raw
