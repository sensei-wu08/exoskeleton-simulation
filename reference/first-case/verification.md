# Reference-output verification

The uploaded result JSON and CSV and executed script are preserved byte-for-byte; hashes are in `../../../models/wrist-model-manifest.json`.

- Coordinate order matches in JSON and CSV.
- Maximum CSV/JSON torque rounding difference: 4.386074836659759e-14 N m.
- Zero-force outputs are zero; doubled and reversed-force outputs match the algebraic scaling/sign relationships.
- Stored torques match `-J^T F` for the recorded Jacobian and force.
- Maximum recorded step-size torque difference: 1.665334536937734e-11 N m.
- Stored input pose, candidate local point and ground point match the case definition.
- Submitted preview XML contains CASE_CONTACT_CANDIDATE attached to /bodyset/Iphalanx3 at the recorded local point.

## Limits

These are file-consistency and numerical-method checks, not independent OpenSim execution on the server. Host-Python tests check the numerical helper on an analytic rotating-point example and supplied artifact consistency. The user executed the GUI integration on their Mac.

The enlarged screenshot still does not isolate the candidate marker from muscle/path visuals. Contact inspection and approval remain pending. The zero/double/reverse checks reuse the same Jacobian and do not replace an independent moment-arm check. No independent moment-arm verification or teammate reproduction is recorded.

**Status: PROVISIONAL. Do not describe these values as validated cup-grasp forces, motor requirements or safety results.**
