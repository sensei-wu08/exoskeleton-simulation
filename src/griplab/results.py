"""Run-result dataclasses shared by the pipeline and the report.

Pure Python; no opensim.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from griplab.core.case import Case
from griplab.core.demand import Demand
from griplab.core.states import Check, Execution, Feasibility, Reason, Source

if TYPE_CHECKING:
    from griplab.core.actuator import ActuatorGeometry
    from griplab.core.compare import Comparison
    from griplab.core.multijoint import CoupledSolution
    from griplab.core.solver1d import ForceSolution

# The steps after the poses that can fail and leave a completed run at exit 7, in the order they
# are named. ``motion_checks`` is a coupled sweep's per-actuator stroke and speed checks.
MOTION_CHECKS_STEP = "motion_checks"
POST_PROCESSING_STEPS = ("summaries", "comparison", MOTION_CHECKS_STEP)


@dataclass
class CandidateResult:
    candidate_id: str
    pose_id: str
    geometry: "ActuatorGeometry | None" = None
    solution: "ForceSolution | None" = None
    checks: list[Check] = field(default_factory=list)
    feasibility: Feasibility = Feasibility.UNASSESSED
    error: Reason | None = None
    message: str | None = None
    # Why the feasibility is what it is (from the modelled checks), and a one-line verdict that
    # carries the sources: "feasible — synthetic mount, synthetic hardware".
    reasons: tuple[Reason, ...] = ()
    verdict: str | None = None
    # The candidate's own source label: ``feasibility_source(mount, hardware)`` (the weaker of
    # the mount and the hardware, the same rule as the CSV required-force row); an errored
    # candidate carries its declared mount source. The report's top-level ``source`` is the
    # demand/backend source and says nothing about a candidate.
    source: Source | None = None


@dataclass
class PoseResult:
    pose_id: str
    requested_rad: dict[str, float]
    actual_rad: dict[str, float] | None
    demand: Demand | None
    candidates: list[CandidateResult]
    coupled: "CoupledSolution | None"
    reference_check: Check | None
    error: Reason | None
    message: str | None


@dataclass
class RunResult:
    case: Case
    source: Source
    execution: Execution
    poses: list[PoseResult]
    summaries: list  # list[CandidateSummary]
    comparison: "Comparison | None"
    logs: list[str]
    # Post-processing steps that did not run to completion: any of ``POST_PROCESSING_STEPS``
    # -> a non-empty reason. The run itself still completes; the CLI exits 7.
    post_processing: dict[str, str] = field(default_factory=dict)
    # Steps that do not apply to this kind of run, with the reason: ``"summaries"`` and
    # ``"comparison"`` -> why. A coupled run solves its candidates together, so they are never
    # ranked against each other. Not a failure: ``post_processing`` stays empty.
    post_processing_not_applicable: dict[str, str] = field(default_factory=dict)
    # A coupled sweep's per-actuator force direction changes (``CoupledDirectionChange``, reason
    # FORCE_DIRECTION_CHANGE): warnings with pose ids and the sampling note, never failures.
    coupled_warnings: list = field(default_factory=list)
    # Why a declared reference (``model.reference_sha256``) produced no check on any pose, or
    # None when none was declared or a pose was checked. The CLI head line flags it.
    reference_uncompared: str | None = None

    @property
    def n_failed_poses(self) -> int:
        """Poses that recorded an error (derived from ``poses``)."""
        return sum(1 for p in self.poses if p.error is not None)

    @property
    def partial(self) -> bool:
        """True when at least one pose failed (derived from ``poses``)."""
        return self.n_failed_poses > 0
