"""OpenSim force-component cross-check of griplab's actuator maths (G6.1-G6.6), and the preview export.

A copy of the loaded model gets one `PointToPointActuator` between the candidate's two
attachment points, with every existing force switched off. OpenSim then says which generalized
forces that actuator produces, independently of griplab's own Jacobian-based transmission R.
Evidence, API calls and caveats are in docs/opensim-actuator-notes.md.

opensim is imported lazily, inside the functions, so importing this module never needs it.
"""

from __future__ import annotations

import math
import os
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np

from griplab.core.backend import unknown_name_error, vec3_arg
from griplab.core.case import Candidate
from griplab.core.kinematics import verify_readback
from griplab.core.states import GripLabError, Reason
from griplab.osim.backend import ASSEMBLY_ACCURACY, LOCKED_TOL_RAD
from griplab.osim.model import LoadedModel

ACTUATOR_NAME = "griplab_actuator"
# The actuator's force is control x optimal_force; 1.0 makes the control equal the force in N.
OPTIMAL_FORCE = 1.0
# Sign that maps a positive OpenSim control to griplab push (force along e = unit(B - A)).
# Established on pip-dorsal at the first-case pose: control +1 gives +R (see the notes file and
# tests/osim/test_component.py::test_push_sign_is_plus_one_on_pip_dorsal).
P2P_PUSH_SIGN = +1

PREVIEW_MODEL = "preview.osim"
PREVIEW_README = "PREVIEW_README.txt"
_REQUIRED_PROVENANCE = ("source_model_sha256", "candidate_id", "candidate_source")


def _opensim():
    import opensim as osim

    return osim


def _wrap(exc: Exception, what: str, reason: Reason) -> GripLabError:
    """An OpenSim failure as a GripLabError. Build-time failures use MODEL_PARSE_ERROR; runtime
    failures at a pose (coordinates, controls, inverse dynamics) use ASSEMBLY_MISMATCH, as
    osim/backend.py does."""
    return GripLabError(reason, f"{what}: {type(exc).__name__}: {exc}")


# -- building --------------------------------------------------------------------------------

def build_actuated_model(lm: LoadedModel, candidate: Candidate) -> tuple[Any, Any]:
    """(model, state): a copy of `lm.model` whose only force is `griplab_actuator` on the candidate.

    The copy is made with `osim.Model(lm.model)`, so neither `lm.model` nor the source file
    changes. Every existing force gets `appliesForce = False`; the new PointToPointActuator uses
    body-local points and optimal_force 1.0. Raises GripLabError(INVALID_INPUT, "duplicate
    actuator") if `lm.model` already has a force named `griplab_actuator`.
    """
    osim = _opensim()
    src = lm.model
    try:
        if src.getForceSet().contains(ACTUATOR_NAME):
            raise GripLabError(
                Reason.INVALID_INPUT,
                f"duplicate actuator: the model already has a force named {ACTUATOR_NAME!r}",
            )
        bs = src.getBodySet()
        bodies = [bs.get(i).getName() for i in range(bs.getSize())]
    except GripLabError:
        raise
    except Exception as exc:
        raise _wrap(exc, "cannot read the model's forces and bodies", Reason.MODEL_PARSE_ERROR) from exc

    for end in (candidate.a, candidate.b):
        if end.body == "ground":
            # PointToPointActuator attaches to Bodies only; ground is not in the BodySet.
            raise GripLabError(
                Reason.UNSUPPORTED_SCOPE,
                "ground endpoints are not supported by the OpenSim cross-check "
                "(PointToPointActuator attaches to model bodies only)",
                field=end.body,
            )
        if end.body not in bodies:
            raise unknown_name_error(Reason.BODY_NOT_FOUND, "body", end.body, bodies)
    if candidate.a.body == candidate.b.body:
        raise GripLabError(
            Reason.SAME_BODY,
            f"both attachments are on {candidate.a.body!r}; the actuator would apply no torque",
        )
    pa = vec3_arg(candidate.a.point_local_m, "a.point_local_m")
    pb = vec3_arg(candidate.b.point_local_m, "b.point_local_m")

    try:
        model = osim.Model(src)
        fs = model.getForceSet()
        for i in range(fs.getSize()):
            fs.get(i).set_appliesForce(False)
        act = osim.PointToPointActuator()
        act.setName(ACTUATOR_NAME)
        act.set_bodyA(candidate.a.body)
        act.set_bodyB(candidate.b.body)
        act.set_points_are_global(False)
        act.set_pointA(osim.Vec3(*pa.tolist()))
        act.set_pointB(osim.Vec3(*pb.tolist()))
        act.set_optimal_force(OPTIMAL_FORCE)
        model.addForce(act)
        model.set_assembly_accuracy(ASSEMBLY_ACCURACY)
        state = model.initSystem()
    except Exception as exc:
        raise _wrap(exc, "cannot build the actuated model", Reason.MODEL_PARSE_ERROR) from exc
    return model, state


# -- evaluation ------------------------------------------------------------------------------

def _control_value(control: float) -> float:
    if isinstance(control, bool):
        raise GripLabError(Reason.INVALID_INPUT, "control must be a number", field="control")
    try:
        c = float(control)
    except (TypeError, ValueError):
        raise GripLabError(Reason.INVALID_INPUT, "control must be a number", field="control") from None
    if not math.isfinite(c):
        raise GripLabError(Reason.NON_FINITE, "control is not finite", field="control")
    return c


def _coordinates(model, state) -> tuple[dict[str, Any], frozenset[str]]:
    try:
        cs = model.getCoordinateSet()
        coords = {cs.get(i).getName(): cs.get(i) for i in range(cs.getSize())}
        dependent = frozenset(n for n, c in coords.items() if c.isDependent(state))
    except Exception as exc:
        raise _wrap(exc, "cannot read the model's coordinates", Reason.ASSEMBLY_MISMATCH) from exc
    return coords, dependent


def _set_pose(model, state, coords, dependent, pose_rad: Mapping[str, float]) -> None:
    """Set every independent coordinate from `pose_rad` (none may be omitted), assemble, check."""
    for name in pose_rad:
        if name not in coords:
            raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", name, coords)
    for name in pose_rad:
        if name in dependent:
            raise GripLabError(
                Reason.DEPENDENT_COORDINATE,
                f"{name!r} is a dependent (constrained) coordinate; it cannot be set",
                field=name,
            )
    requested: dict[str, float] = {}
    for name in coords:
        if name in dependent:
            continue
        if name not in pose_rad:
            raise GripLabError(Reason.MISSING_FIELD, f"pose is missing coordinate {name!r}", field=name)
        try:
            v = float(pose_rad[name])
        except (TypeError, ValueError):
            raise GripLabError(Reason.INVALID_INPUT, f"{name} must be a number", field=name) from None
        if not math.isfinite(v):
            raise GripLabError(Reason.NON_FINITE, f"{name} is not finite", field=name)
        requested[name] = v
    try:
        for name, v in requested.items():
            c = coords[name]
            if c.getLocked(state):
                held = float(c.getValue(state))
                if not abs(v - held) <= LOCKED_TOL_RAD:
                    raise GripLabError(
                        Reason.UNSUPPORTED_SCOPE,
                        f"{name} is locked at {held!r} rad; requested {v!r} rad",
                        field=name,
                    )
                requested[name] = held
            else:
                c.setValue(state, v, False)
        model.assemble(state)
        actual = {n: float(coords[n].getValue(state)) for n in requested}
    except GripLabError:
        raise
    except Exception as exc:
        raise _wrap(exc, "pose could not be assembled", Reason.ASSEMBLY_MISMATCH) from exc
    verify_readback(requested, actual)


def _u_index_map(osim, state, coords, coordinates: Sequence[str]) -> dict[str, int]:
    """Coordinate -> generalized-speed index, by probing: zero U, set the coordinate's speed to 1,
    record the one index that became non-zero. Leaves U at zero."""
    nu = state.getNU()
    out: dict[str, int] = {}
    try:
        for name in coordinates:
            state.setU(osim.Vector(nu, 0.0))
            coords[name].setSpeedValue(state, 1.0)
            u = state.getU()
            hits = [k for k in range(u.size()) if u.get(k) != 0.0]
            if len(hits) != 1:
                raise GripLabError(
                    Reason.UNSUPPORTED_SCOPE,
                    f"{name} does not map to exactly one generalized speed (indices {hits})",
                    field=name,
                )
            out[name] = hits[0]
        state.setU(osim.Vector(nu, 0.0))
    except GripLabError:
        raise
    except Exception as exc:
        raise _wrap(exc, "cannot map coordinates to generalized speeds", Reason.ASSEMBLY_MISMATCH) from exc
    return out


def _speed_index_map(model, state, coordinates: Sequence[str]) -> dict[str, int]:
    """Coordinate -> generalized-speed index for `coordinates` (validated). Leaves U at zero."""
    coords, dependent = _coordinates(model, state)
    _check_output_coordinates(coords, dependent, coordinates)
    return _u_index_map(_opensim(), state, coords, coordinates)


def _check_output_coordinates(coords, dependent, coordinates: Sequence[str]) -> None:
    for name in coordinates:
        if name not in coords:
            raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", name, coords)
    for name in coordinates:
        if name in dependent:
            raise GripLabError(
                Reason.DEPENDENT_COORDINATE,
                f"{name!r} is a dependent (constrained) coordinate; its generalized force is "
                "not reported independently",
                field=name,
            )


def _control_index(model) -> int:
    """Index of griplab_actuator's control: the sum of numControls() over the actuators before it."""
    try:
        acts = model.getActuators()
        idx = 0
        for i in range(acts.getSize()):
            a = acts.get(i)
            if a.getName() == ACTUATOR_NAME:
                return idx
            idx += a.numControls()
    except Exception as exc:
        raise _wrap(exc, "cannot read the model's actuators", Reason.ASSEMBLY_MISMATCH) from exc
    raise GripLabError(
        Reason.INVALID_INPUT,
        f"the model has no {ACTUATOR_NAME!r}; build it with build_actuated_model",
    )


def _prepare(model, state, pose_rad, control, coordinates):
    """Pose set, speeds zero, the actuator's control applied, Dynamics realised.

    Returns (osim, u-index map, actuator)."""
    osim = _opensim()
    c = _control_value(control)
    coordinates = list(coordinates)
    if len(set(coordinates)) != len(coordinates):
        raise GripLabError(Reason.INVALID_INPUT, f"duplicate coordinate names in {coordinates!r}")
    idx = _control_index(model)
    coords, dependent = _coordinates(model, state)
    _check_output_coordinates(coords, dependent, coordinates)
    _set_pose(model, state, coords, dependent, pose_rad)
    umap = _u_index_map(osim, state, coords, coordinates)
    try:
        model.realizeVelocity(state)
        ctrl = osim.Vector(model.getNumControls(), 0.0)
        ctrl.set(idx, c)
        model.setControls(state, ctrl)
        model.realizeDynamics(state)
        act = model.getForceSet().get(ACTUATOR_NAME)
    except Exception as exc:
        raise _wrap(exc, "OpenSim could not apply the actuator control", Reason.ASSEMBLY_MISMATCH) from exc
    return osim, umap, act


def raw_inverse_dynamics_at_control(
    model, state, pose_rad: Mapping[str, float], control: float, coordinates: Sequence[str]
) -> np.ndarray:
    """-InverseDynamicsSolver(model).solve(state, udot = 0) at one control, ordered like `coordinates`.

    With zero speeds and zero accelerations this is the generalized force applied by every
    enabled force plus gravity (zero on this model: its masses are zero). Not differenced.
    """
    osim, umap, _ = _prepare(model, state, pose_rad, control, coordinates)
    try:
        tau = osim.InverseDynamicsSolver(model).solve(state, osim.Vector(state.getNU(), 0.0))
        out = np.array([-tau.get(umap[n]) for n in coordinates], dtype=np.float64) + 0.0
    except Exception as exc:
        raise _wrap(exc, "OpenSim inverse dynamics failed", Reason.ASSEMBLY_MISMATCH) from exc
    if not np.all(np.isfinite(out)):
        raise GripLabError(Reason.NON_FINITE, "OpenSim inverse dynamics returned a non-finite value")
    return out


def component_generalized_forces(
    model, state, pose_rad: Mapping[str, float], control: float, coordinates: Sequence[str]
) -> np.ndarray:
    """The actuator's generalized force on `coordinates` at `control` (N·m per coordinate).

    Raw inverse dynamics at `control` minus raw inverse dynamics at 0, so any non-actuator term
    (gravity, if masses were ever non-zero) cancels. Equals P2P_PUSH_SIGN * R * control * optimal_force.
    """
    at_control = raw_inverse_dynamics_at_control(model, state, pose_rad, control, coordinates)
    at_zero = raw_inverse_dynamics_at_control(model, state, pose_rad, 0.0, coordinates)
    return at_control - at_zero


def actuator_record_force(model, state, pose_rad: Mapping[str, float], control: float) -> float:
    """The applied force OpenSim records for griplab_actuator (getRecordValues[0]) at `control`.

    It is one scalar: the equal and opposite endpoint forces along the line of action share it.
    """
    _, _, act = _prepare(model, state, pose_rad, control, ())
    try:
        vals = act.getRecordValues(state)
        f = float(vals.get(0))
    except Exception as exc:
        raise _wrap(exc, "cannot read the actuator's record values", Reason.ASSEMBLY_MISMATCH) from exc
    return f


# -- preview export --------------------------------------------------------------------------

def export_preview(model, out_dir: Path, provenance: Mapping[str, Any]) -> Path:
    """Write `preview.osim` and `PREVIEW_README.txt` into `out_dir`; return the .osim path.

    `provenance` must carry source_model_sha256, candidate_id and candidate_source; every key is
    copied into the README. A non-Mapping `provenance` is INVALID_INPUT. Nothing is written
    outside `out_dir`.

    Both files are written under temporary names (`.preview.osim.tmp`, `.PREVIEW_README.txt.tmp`)
    and then renamed. If either final name or either temporary name already exists, the call
    refuses with OUTPUT_EXISTS before writing anything. On any failure, only the files this call
    created are removed, and `out_dir` too if this call created it, so a failed call leaves
    nothing behind.

    Not overwriting is best-effort only: each final name is checked again just before its
    rename, but a file that appears between that check and `os.replace` would be overwritten.
    There is no atomic no-overwrite rename here.
    """
    if not isinstance(provenance, Mapping):
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"preview provenance must be a mapping, not {type(provenance).__name__}",
            field="provenance",
        )
    missing = [k for k in _REQUIRED_PROVENANCE if not provenance.get(k)]
    if missing:
        raise GripLabError(
            Reason.MISSING_FIELD, f"preview provenance is missing {', '.join(missing)}", field=missing[0]
        )
    out_dir = Path(out_dir)
    model_path = out_dir / PREVIEW_MODEL
    readme_path = out_dir / PREVIEW_README
    tmp_model = out_dir / f".{PREVIEW_MODEL}.tmp"
    tmp_readme = out_dir / f".{PREVIEW_README}.tmp"
    # Temp names too: the rollback below deletes them, so they must be files this call creates.
    for p in (model_path, readme_path, tmp_model, tmp_readme):
        _refuse_existing(p)
    try:
        act = model.getForceSet().get(ACTUATOR_NAME)
        p2p = _opensim().PointToPointActuator.safeDownCast(act)
        a_body, b_body = p2p.get_bodyA(), p2p.get_bodyB()
        pa, pb = p2p.get_pointA(), p2p.get_pointB()
        pa = [pa.get(i) for i in range(3)]
        pb = [pb.get(i) for i in range(3)]
        optimal = float(p2p.get_optimal_force())
    except Exception as exc:
        raise _wrap(exc, f"the model has no usable {ACTUATOR_NAME!r}", Reason.INVALID_INPUT) from exc

    lines = [
        "griplab actuator preview",
        "",
        "This model is a visual preview only. It is not a validated simulation, a motor",
        "selection or a safety result, and it approves no powered testing on a person.",
        "",
        f"The actuator ({ACTUATOR_NAME}) is an ideal force element only: an OpenSim",
        "PointToPointActuator pulling or pushing along the straight line between two points.",
        "It has no CAD, no housing or mass, no hard stops, no contact and no friction.",
        "Length, stroke and force limits are not modelled here.",
        f"optimal_force = {optimal:g} is a scale factor, not a hardware rating or limiter;",
        "limits are enforced only by griplab.core.feasibility.",
        "Every other force in the source model has appliesForce = false.",
        "",
        f"Attachment A: {a_body} local {pa} m",
        f"Attachment B: {b_body} local {pb} m",
        "",
        "Provenance:",
    ]
    lines += [f"  {k}: {provenance[k]}" for k in sorted(provenance, key=str)]

    # Write both files under temporary names, then rename. On any failure every file this call
    # created is removed (and the folder too, if this call made it), so nothing is left half-done.
    created_dir = not out_dir.exists()
    made: list[Path] = []
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        made.append(tmp_model)
        if model.printToXML(str(tmp_model)) is False or not tmp_model.is_file():
            raise OSError(f"OpenSim did not write {tmp_model}")
        made.append(tmp_readme)
        tmp_readme.write_text("\n".join(lines) + "\n", encoding="utf-8")
        _refuse_existing(model_path)  # re-check: something may have appeared since the start
        os.replace(tmp_model, model_path)
        made.append(model_path)
        _refuse_existing(readme_path)
        os.replace(tmp_readme, readme_path)
    except Exception as exc:
        for p in made:
            try:
                p.unlink(missing_ok=True)
            except OSError as cleanup:
                exc.add_note(f"additionally, could not remove {p}: {cleanup}")
        if created_dir:
            try:
                out_dir.rmdir()
            except OSError:
                pass  # not empty or not removable: leave it
        if isinstance(exc, GripLabError):
            raise
        raise _wrap(exc, f"cannot write the preview to {out_dir}", Reason.INVALID_INPUT) from exc
    return model_path


def _refuse_existing(p: Path) -> None:
    if p.exists():
        raise GripLabError(Reason.OUTPUT_EXISTS, f"{p} already exists", field=str(p))
