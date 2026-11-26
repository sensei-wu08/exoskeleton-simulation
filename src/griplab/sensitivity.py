"""Sampling sensitivity: run a case at its own pose step and at a finer one, and compare (G8.7).

The force a linear actuator must supply is ``tau / R``, so it peaks sharply where the
transmission ``R`` is near zero. A coarse pose grid can step right over that peak. This runs the
case twice, the second time with ``refine_pose_range(pose_range, factor)``, and reports what the
finer run saw that the coarser one missed. A finer grid is still a set of discrete samples: no
change here does not prove that nothing lies between the poses.
"""

from __future__ import annotations

from collections.abc import Callable
import dataclasses
from dataclasses import dataclass

from griplab.core.backend import KinematicsBackend
from griplab.core.case import Case, parse_case
from griplab.core.compare import compare_runs, refine_pose_range
from griplab.core.states import GripLabError, Reason
from griplab.core.sweep import SAMPLING_NOTE
from griplab.pipeline import run_pipeline
from griplab.results import RunResult


@dataclass(frozen=True)
class SamplingSensitivity:
    """The coarse and fine runs, and ``changes`` (``compare_runs(coarse, fine)``)."""

    factor: int
    n_coarse_poses: int
    n_fine_poses: int
    changes: dict[str, dict]
    note: str
    coarse: RunResult
    fine: RunResult


def sampling_sensitivity(
    case: Case,
    backend_factory: Callable[[], KinematicsBackend],
    factor: int = 2,
) -> SamplingSensitivity:
    """Run ``case`` as written and again ``factor`` times more finely sampled.

    ``backend_factory`` is called once per run, so each run gets its own backend. The refined
    case takes the coarse case's already-resolved ``model`` reference, so a relative model path
    is resolved the same way for both runs. The case is not modified.
    Raises GripLabError(MISSING_FIELD, ``pose_range``) when the case has no pose range, and
    GripLabError(INVALID_INPUT) for a bad factor, both before anything runs.
    """
    if case.scope.solver == "coupled":
        raise GripLabError(
            Reason.UNSUPPORTED_SCOPE,
            "sampling sensitivity compares candidates one by one; it is not available for "
            "solver 'coupled' (a coupled set is solved together)",
            "scope.solver",
        )
    if case.pose_range is None:
        raise GripLabError(Reason.MISSING_FIELD, "the case has no pose_range to refine", "pose_range")
    raw = dict(case.raw)
    raw["pose_range"] = refine_pose_range(case.pose_range, factor)
    fine_case = dataclasses.replace(parse_case(raw), model=case.model)
    coarse = run_pipeline(case, backend_factory())
    fine = run_pipeline(fine_case, backend_factory())
    return SamplingSensitivity(
        factor=factor,
        n_coarse_poses=len(case.poses),
        n_fine_poses=len(fine_case.poses),
        changes=compare_runs(coarse, fine),
        note=f"{SAMPLING_NOTE}; a finer grid is still a sample, not proof that no peak is missed",
        coarse=coarse,
        fine=fine,
    )
