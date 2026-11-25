"""Machine-readable audit of a loaded OpenSim model (G1.4). opensim is never imported here:
everything is read through the LoadedModel's own objects, so this module imports without OpenSim."""

from __future__ import annotations

import math
from typing import Any

from griplab.osim.environment import is_zero_inertia
from griplab.osim.model import LoadedModel

_MOTION_TYPES = {1: "rotational", 2: "translational", 3: "coupled"}


def _finite(value: Any) -> float | None:
    """float(value), or None when it is not a finite number. NaN and Infinity never reach the audit."""
    try:
        x = float(value)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _deg(value: Any) -> float | None:
    x = _finite(value)
    return None if x is None else math.degrees(x)


def _items(opensim_set: Any):
    for i in range(opensim_set.getSize()):
        yield opensim_set.get(i)


def _base_body(frame: Any, what: str, warnings: list[str]) -> str | None:
    try:
        return str(frame.findBaseFrame().getName())
    except Exception as exc:
        warnings.append(f"base_body_unresolved:{what}:{type(exc).__name__}")
        return None


def _vec3(v: Any) -> list[float | None]:
    return [_finite(v.get(i)) for i in range(3)]


def _body_entry(body: Any) -> dict:
    inertia = body.getInertia()
    components = [*_vec3(inertia.getMoments()), *_vec3(inertia.getProducts())]
    # A non-finite component is unknown, which is not zero: it must not count as a zero inertia.
    # None (unknown) when any component is non-finite; never False, which would read as "known, non-zero".
    zero = is_zero_inertia(components) if all(c is not None for c in components) else None
    return {"name": str(body.getName()), "mass_kg": _finite(body.getMass()), "inertia_zero": zero}


def _coordinate_entry(coord: Any, state: Any) -> dict:
    motion = _MOTION_TYPES.get(int(coord.getMotionType()), "unknown")
    lo, hi, default = coord.getRangeMin(), coord.getRangeMax(), coord.getDefaultValue()
    entry: dict = {"name": str(coord.getName()), "motion_type": motion}
    if motion == "rotational":
        entry["range_deg"] = [_deg(lo), _deg(hi)]
        entry["default_deg"] = _deg(default)
    elif motion == "translational":
        entry["range_m"] = [_finite(lo), _finite(hi)]
        entry["default_m"] = _finite(default)
    else:  # coupled/unknown: the unit is not known, so say so instead of calling it degrees or metres
        entry["range_raw"] = [_finite(lo), _finite(hi)]
        entry["default_raw"] = _finite(default)
    entry["locked"] = bool(coord.getLocked(state))
    entry["dependent"] = bool(coord.isDependent(state))
    return entry


def _joint_entry(joint: Any, warnings: list[str]) -> dict:
    name = str(joint.getName())
    return {
        "name": name,
        "type": str(joint.getConcreteClassName()),
        "parent_body": _base_body(joint.getParentFrame(), f"{name}.parent", warnings),
        "child_body": _base_body(joint.getChildFrame(), f"{name}.child", warnings),
        "coordinates": [str(joint.get_coordinates(i).getName()) for i in range(joint.numCoordinates())],
    }


def _marker_entry(marker: Any, warnings: list[str]) -> dict:
    name = str(marker.getName())
    frame = marker.getParentFrame()
    return {
        "name": name,
        "body": _base_body(frame, f"marker:{name}", warnings),
        "location_m": _vec3(marker.get_location()),  # in the marker's parent frame
    }


def _typed(item: Any) -> dict:
    return {"name": str(item.getName()), "type": str(item.getConcreteClassName())}


def suitability(bodies: list[dict], coordinates: list[dict]) -> dict:
    """What the model supports, computed from the audit data (not hard-coded)."""
    independent = [c for c in coordinates if not c["dependent"]]
    static = "supported" if independent else "unsupported: no independent coordinates"
    if not bodies:
        dynamics = "unsupported: no bodies"
    elif unknown := [b["name"] for b in bodies if b["mass_kg"] is None or b["inertia_zero"] is None]:
        dynamics = f"unassessed: mass/inertia unknown for {', '.join(unknown)}"
    elif all(b["mass_kg"] == 0 and b["inertia_zero"] for b in bodies):
        dynamics = "unsupported: all masses/inertias zero"
    else:
        dynamics = "supported"
    return {"static_external_load": static, "dynamics": dynamics}


def audit_model(lm: LoadedModel) -> dict:
    """Describe the loaded model as plain JSON-safe data. Non-finite numbers become None."""
    model, state = lm.model, lm.state
    warnings: list[str] = [str(w) for w in lm.warnings]

    bodies = [_body_entry(b) for b in _items(model.getBodySet())]
    joints = [_joint_entry(j, warnings) for j in _items(model.getJointSet())]
    coordinates = [_coordinate_entry(c, state) for c in _items(model.getCoordinateSet())]
    frames = [
        {
            "name": str(f.getName()),
            "type": str(f.getConcreteClassName()),
            "base_body": _base_body(f, f"frame:{f.getName()}", warnings),
        }
        for f in model.getFrameList()
    ]
    return {
        "model_name": str(model.getName()),
        "sha256": lm.sha256,
        "opensim_version": lm.opensim_version,
        "bodies": bodies,
        "joints": joints,
        "coordinates": coordinates,
        "frames": frames,
        "constraints": [_typed(c) for c in _items(model.getConstraintSet())],
        "forces": [_typed(f) for f in _items(model.getForceSet())],
        "markers": [_marker_entry(m, warnings) for m in _items(model.getMarkerSet())],
        "warnings": warnings,
        "suitability": suitability(bodies, coordinates),
    }
