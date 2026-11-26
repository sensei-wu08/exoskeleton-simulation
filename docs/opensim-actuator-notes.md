# OpenSim actuator cross-check notes (Task 16, G6.1–G6.6)

`src/griplab/osim/component.py` puts an OpenSim `PointToPointActuator` between a candidate's two
attachment points and asks OpenSim which generalized forces it produces. That answer is
independent of griplab's own transmission `R = (J_B − J_A)·e` (finite-difference Jacobians in
`griplab.core.actuator`), so agreement between the two checks the sign convention and the maths.

**optimal_force is a scale factor, not a hardware rating or limiter; limits are enforced only by griplab.core.feasibility.**

## Environment

- OpenSim `4.6-2026-03-31-d6972f9e6` (from `opensim.GetVersion()`), Python 3.12, `griplab` conda env.
- Model: `Wrist_Model` from `GRIPLAB_MODEL` (`wrist.osim`), 25 existing forces, 14 generalized speeds.
- Probed 26 Nov 2026.

## API calls used

Building (`build_actuated_model`):

- `osim.Model(lm.model)`: copy; the loaded model and the source file are not changed.
- `model.getForceSet().get(i).set_appliesForce(False)` for every existing force.
- `osim.PointToPointActuator()`, `setName("griplab_actuator")`, `set_bodyA(name)`,
  `set_bodyB(name)` (body names, not objects: there is no `setBodyA` in the 4.6 Python bindings),
  `set_points_are_global(False)`, `set_pointA(Vec3)`, `set_pointB(Vec3)`, `set_optimal_force(1.0)`.
- `model.addForce(act)`, `model.set_assembly_accuracy(1e-12)`, `model.initSystem()`.

Ground endpoints are rejected with `unsupported_scope`: the actuator attaches to model bodies
only, and ground is not in the BodySet. Both ends on one body is `same_body`.

Evaluating (`raw_inverse_dynamics_at_control`, `component_generalized_forces`):

1. `Coordinate.setValue(state, v, False)` for every independent coordinate (none may be omitted),
   `model.assemble(state)`, read-back check. Speeds: `state.setU(Vector(nu, 0))`,
   `model.realizeVelocity(state)`.
2. Control index = sum of `numControls()` over `model.getActuators()` before `griplab_actuator`
   (25 of 26 on this model). `ctrl = Vector(model.getNumControls(), 0)`, `ctrl.set(idx, c)`,
   `model.setControls(state, ctrl)`, `model.realizeDynamics(state)`.
3. `tau = -InverseDynamicsSolver(model).solve(state, Vector(nu, 0))`. With zero speeds and zero
   accelerations this is the generalized force from all enabled forces plus gravity.
   `component_generalized_forces` returns the value at the control minus the value at control 0,
   so any non-actuator term cancels (gravity is zero today only because the masses are zero).
4. Coordinate → u-index map, by probing: zero U, `coord.setSpeedValue(state, 1)`, record the one
   index that becomes non-zero. On this model `MCP2_flex`→11, `PIP_flex`→12, `DIP_flex`→13.
   The map is rebuilt on each call (it is cheap); a coordinate that touches other than exactly
   one speed is rejected as `unsupported_scope`.
5. The output coordinates (the ones whose generalized forces are returned) are checked first.
   An unknown name is `coordinate_not_found`, with suggestions. A dependent (constrained)
   coordinate, such as `rotaxis_auxprfem_r3`, is `dependent_coordinate`, because its
   generalized force is not reported on its own. The same two checks apply to the pose keys.

`getMultibodySystem()` returns an opaque `SwigPyObject` in Python, so
`getRigidBodyForces`/`getMobilityForces` cannot be used; inverse dynamics is the route.

## Evidence for `P2P_PUSH_SIGN = +1`

`pip-dorsal` (placeholder mount, `synthetic_fixture`), first-case pose, coordinates
`(MCP2_flex, PIP_flex, DIP_flex)`:

| control | OpenSim generalized force (N·m)            | record value |
|--------:|--------------------------------------------|-------------:|
|    +1.0 | (−5.6e-17, **+0.0036351139054695**, 0.0)   | 1.0          |
|    −1.0 | (+5.6e-17, −0.0036351139054695, 0.0)       | −1.0         |
|     0.0 | (0.0, 0.0, 0.0)                            | 0.0          |
|    +2.5 | (−1.4e-16, +0.0090877847636738, 0.0)       | 2.5          |

Raw (undifferenced) inverse dynamics at control 0: exactly (0.0, 0.0, 0.0).

griplab's `R` from `actuator_geometry` on a separate `OpenSimBackend`:
(1.1e-11, **+0.0036351139102689**, 0.0) m/rad. OpenSim minus griplab at control +1:
(−1.1e-11, −4.8e-12, 0.0).

So a positive OpenSim control produces `+R × control`: a positive control is griplab push
(force along `e = unit(B − A)`), and `P2P_PUSH_SIGN = +1`. Negative control reverses it, zero
control gives an exact zero, and 2.5 scales it by 2.5. This matches the audit on the old sheet
seed (R_PIP = −0.018069, also `+1`). The test
`test_push_sign_is_plus_one_on_pip_dorsal` re-establishes this on every run.

## Both endpoint forces (G0.5)

`getRecordLabels()` of the actuator is `['griplab_actuator']` and `getRecordValues(state)` holds
one value: the applied (signed) force, equal to `control × optimal_force` (checked for +1, −1,
2.5 and 0 in `test_record_values_expose_applied_force`). The two endpoint forces are not
reported separately; they are this one scalar acting equal and opposite along the line of
action. Their generalized effect is cross-checked through inverse dynamics above.

## Save and reload (G6.5)

`model.printToXML(path)` then `osim.Model(path)` + `initSystem()` reproduces the generalized
force to 1e-9 (test `test_save_reload_reproduces_mapping`; files go to pytest's `tmp_path` only).

## Preview export

`export_preview(model, out_dir, provenance)` writes `preview.osim` and `PREVIEW_README.txt` into
`out_dir` only, refuses to overwrite (`output_exists`), and needs `source_model_sha256`,
`candidate_id` and `candidate_source` in `provenance`. The README says the actuator is an ideal
force element only, with no CAD, hard stops, contact or friction, and repeats the line above
about `optimal_force`. The preview is for looking at, not for validation.

How the files are written:

- **Provenance must be a mapping.** Anything else (None, a string, a list) is `invalid_input`.
  A missing required key is `missing_field`. In both cases nothing is created.
- **Refusal up front.** If `preview.osim`, `PREVIEW_README.txt`, `.preview.osim.tmp` or
  `.PREVIEW_README.txt.tmp` already exists in `out_dir`, the call refuses with `output_exists`
  before writing anything. The temporary names are included because the rollback deletes
  them, so they must always be files this call created.
- **Temp, then rename.** The model is printed to `.preview.osim.tmp` and the README to
  `.PREVIEW_README.txt.tmp`. Each is then renamed to its final name with `os.replace`. Each
  final name is checked again just before its rename, and `output_exists` is raised if it has
  appeared.
- **Rollback on failure.** On any failure, only the files this call created are removed, and
  `out_dir` too if this call created it. Failures include the model write (including
  `printToXML` returning False), the README write, a rename, or a target that appears late.
  A failed call leaves no files.
- **Best-effort only.** A file that appears between the last check and `os.replace` would
  still be overwritten. There is no atomic no-overwrite rename here.
