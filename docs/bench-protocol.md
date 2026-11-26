# Controlled bench check: protocol (G11.8)

> **This protocol is not approval for powered wearer testing.** It is also not a validated
> simulation, a motor selection or a safety result. It describes how to compare griplab's
> predictions with measurements on a bench fixture with known loads and geometry. Nobody wears
> the fixture. Powered actuation of anything attached to a person needs its own review, which is
> outside this document.

**Status: a plan for review. It has not been run.** Executing it is a human task. The
acceptance tolerance and the fixture design are for the reviewers to agree before any
measurement (see "Acceptance").

## What this checks

griplab predicts, for a pose, a load and a straight actuator between two attachment points A
and B:

- the actuator's axial force `f` (positive = push) that gives the assistance torque,
  `f = tau_assist / R`;
- the leverage `R` (m/rad), and the actuator length `L` between A and B;
- the torque needed to hold the load at each joint (`holding_torque`).

It assumes a static load, ideal pin joints, no friction, no mass or inertia, and ideal fixed
supports on every non-target joint. The bench check asks: on a real fixture where those
assumptions are made true as far as possible, does the measured force match the prediction, and
if not, why not?

A match is evidence that the maths and sign convention hold for that fixture. It is not
evidence for a real hand, a real wearer or a real actuator.

## Fixtures

There are two stages. Do stage A first.

**Stage A: planar mechanism, built to griplab's analytic test finger.** This tests the maths
without the OpenSim model. The fixture is a planar three-link finger with hinge axes parallel to
ground +z, matching `griplab.core.analytic.PlanarFinger` with its default dimensions:

| Item | Value |
|---|---|
| Fixed base | body `metacarpal2`, fixed to ground, origin at the MCP hinge |
| Link lengths (proximal / middle / distal) | 45 / 25 / 20 mm (the distal length is not used; tip points are given in the `Iphalanx3` frame) |
| Body frames | `Iphalanx1` origin at the MCP hinge; `Iphalanx2` at the PIP hinge; `Iphalanx3` at the DIP hinge; x along each link; rotation positive counter-clockwise about +z |
| Coordinates | `MCP2_flex`, `PIP_flex`, `DIP_flex`; ranges -10 to 90, -5 to 90, -5 to 90 deg |

The Stage A fixture needs: low-friction hinges with the target joint's angle readable (to a stated
uncertainty), a way to lock the other joints at known angles (these are the "ideal supports"; say
what holds them and what torque it can carry), a known applied load at a known point on the
distal link, and an in-line force sensor in the actuator's axis, with pin joints at A and B.

The `griplab run --backend analytic` command always uses these default dimensions. If the fixture
has other link lengths, either build it to 45 / 25 / 20 mm, or get the prediction with a few lines
of Python (run from the repository root with the `griplab` environment active):

    from pathlib import Path
    from griplab.core.analytic import PlanarFinger
    from griplab.core.case import load_case
    from griplab.pipeline import run_pipeline

    case = load_case(Path("bench_case.json"))                                  # your bench case
    run = run_pipeline(case, PlanarFinger(lengths_m=(0.045, 0.025, 0.020)))    # your lengths, m
    for pose in run.poses:
        if pose.error is not None:
            print(pose.pose_id, "pose error:", pose.error.value, pose.message)
        for c in pose.candidates:
            if c.error is not None:
                print(pose.pose_id, c.candidate_id, "error:", c.error.value, c.message)
            else:
                s = c.solution
                print(pose.pose_id, c.candidate_id, "f_N", s.force_N, "L_m", c.geometry.length_m,
                      f"R_{s.coordinate}_m_per_rad", s.transmission_m_per_rad)

This prints the force (N, push positive), length (m) and leverage at the target coordinate (m/rad).
A failed pose prints its error instead of rows. `f_N` is `None` when the demand is unknown. It writes
no result bundle, so keep the printed output with the bench record. The backend is the analytic
test finger, so treat the values as `synthetic_fixture`, as in a `griplab run --backend analytic` bundle.

**Stage B: real model geometry.** A fixture built to the `Wrist_Model` finger (for example 3D-printed
segments to the model's geometry), with mounts at real, measured body-local points. This stage
needs real attachment data (G0.2, not yet available: the repo only has `synthetic_fixture`
placeholders) and a human decision on how the fixture's frames map to the model's body frames.
Do not start it until that mapping is written down and checked.

## Quantities to fix and record before measuring

| Quantity | Record |
|---|---|
| Fixture identity and photo | |
| Joint angles of all three joints (deg) and the uncertainty of each | |
| Positions of A and B in the local frame of the body each is fixed to (mm), and uncertainty | |
| Load: magnitude (N), direction in ground, application point in a segment's local frame (mm), and uncertainty | |
| Whether the load stays fixed in the world (`ground`) or turns with the segment (a body frame) | |
| What holds each non-target joint, and its stiffness | |
| Force sensor model, range, calibration date, zero offset | |
| Mass of brackets, pins and the sensor (the model ignores weight and inertia) | |
| Friction estimate for the hinges and pins (loading and unloading) | |

Use the fixture's own measured numbers. Do not use the placeholder seeds in `cases/`
(`pip-dorsal`, `mcp-dorsal`, `dip-dorsal`).

## Make the prediction

For each test point, write down the prediction **before** looking at the measurement.

1. **By hand.** Compute the load's moment about the target hinge: `tau_hold = -a . ((p - c) x F)`
   (axis `a`, hinge point `c`, load point `p`, load `F`, all in ground). Compute `R = dL/dq` for the
   fixture's A and B (finite difference of `L`, or the planar moment arm of the actuator about the
   hinge, with its sign). Then `f = tau_assist / R`, with `tau_assist` equal to `tau_hold` when the
   actuator takes the whole load. Positive `f` is push (compression).
2. **With griplab.** Copy `cases/first_case_pip_synthetic.json` (Stage B) or
   `tests/fixtures/analytic_case.json` (Stage A) and change only:
   - `case_id`, and `poses[*].values` (every coordinate listed, in `deg`);
   - `load`: `body`, `point_local` (m), `force` (N), `force_frame` (`ground` or a body name);
   - `candidates[*].a` and `.b`: `body`, `point_local`, `unit` (`m` or `mm`);
   - `hardware`: `null` if the check is only about force, length and leverage (limit checks are then
     `unassessed`);
   - `scope.target_coordinates` and `demand_coordinates`.
   Then run:

       griplab run bench_case.json --out results --backend analytic                   # Stage A
       griplab run bench_case.json --out results --model $env:GRIPLAB_MODEL           # Stage B

3. **Read the prediction** from `results\<run_id>`: in `per_pose.csv` the rows
   `required_force:<coordinate>` (N, push positive), `actuator_length` (m),
   `transmission:<coordinate>` (m/rad, this is `R`), `residual_torque:<coordinate>` and the
   `holding_torque:<coordinate>` rows. The same values are in `report.json`
   (`poses[*].candidates[*].geometry` and `.solution`). Check that the first line says `OK` or the
   expected `COMPLETED, ...` head, and that the unit labels are read correctly.
4. **Compare the hand value and the griplab value first.** They should agree to numerical noise
   (about 1e-9 relative). If not, fix that before the bench: the discrepancy is in the
   fixture description or the case file, not yet in the physics.

Prediction labels stay as griplab gives them. A Stage A prediction is `synthetic_fixture`. A
prediction never becomes "validated" because a bench number agrees with it.

## Test matrix

Choose the points in advance and keep the list with the record.

- At least three poses of the target joint spread over its range.
- At each pose: zero load, at least two load magnitudes, and the reversed load direction if the
  fixture allows it.
- Prefer poses where `|R|` is clearly away from zero. Where `R` is near zero the force
  `tau / R` is large and sensitive. (The 1e-6 m/rad near-zero threshold is a numerical limit,
  not a design margin.) Include one pose near a predicted force direction change only as a
  deliberate sensitivity test.
- Repeat each point at least three times, approaching from both directions, to see friction and
  hysteresis.

## Measure

For every point record: pose angles as read, the actual load applied, the force sensor reading
(N, sign: push positive), the A-to-B distance (mm), and the repeat number. Record the sensor zero
before and after the run. If a joint torque sensor is available, record the holding torque at the
joints too, to compare with the `holding_torque` rows.

## Compare

| Point | Pose (deg) | Load | Predicted `f` (N) | Measured `f` (N) | Difference | Predicted `L` (mm) | Measured `L` (mm) | Predicted `R` (m/rad) | Within tolerance? |
|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | |
| | | | | | | | | | |
| | | | | | | | | | |

## Acceptance

Agree these with the reviewers before the first measurement, and write them down here:

| Item | Entry |
|---|---|
| Force tolerance (N, or a fraction of the reading) | |
| Length tolerance (mm) | |
| How the tolerance was derived (sensor accuracy, angle and geometry uncertainty) | |
| Reviewers | |

Use the sensitivity report (`docs/reports/sensitivity-2026-11-26.md`, "Physical-assumption
sensitivity") to see how far the predicted force moves for a 1 mm shift of an attachment point or the contact
point, a rescaled load and a rotated load direction. The tolerance must not be smaller than the
fixture's own uncertainty explains.

"Pass" means: within the agreed tolerance, for this fixture, these poses and these loads. It does
not mean the model or the tool is validated.

## If the measurement and the prediction disagree

Work down this list in order. Record what you changed and what you found at every step. Do not
change the tolerance, the model or `reference/` to make a number agree.

1. **Measurement.** Re-zero and re-calibrate the sensor. Repeat the point. Compare loading and
   unloading (friction). Check the sensor is in line with the actuator axis.
2. **Sign.** Is the measured sign push-positive? A flipped sign points to the A/B order
   (`e` points from A to B) or the sensor's sign convention.
3. **Geometry.** Re-measure A and B in their segments' local frames, and the hinge positions and
   angles. Re-run griplab with the new values, and with each attachment shifted by the geometry
   uncertainty. If the spread of predictions covers the measurement, the cause is geometry
   uncertainty.
4. **Load.** Re-check its magnitude, direction, application point and frame (`ground` or body).
   A load that turns with the segment is a different case from one fixed in the world.
5. **Model assumptions.** Estimate the effect of what the model leaves out: pin friction, cable or
   link compliance, the weight of brackets and sensor, and supports that are not rigid. If one
   explains the gap, say so with a number, and say the prediction is then outside its stated
   scope.
6. **Numerics.** Check hand value against griplab (step 4 of "Make the prediction"); run
   `docs/reproduce.md` if the software may be at fault; check the run was on the intended
   model hash.
7. **Conclude.** Record one of: fixture error, measurement error, assumption outside the model's
   scope (with the size of the effect), or unexplained. An unexplained discrepancy stays open.

## Record

| Field | Entry |
|---|---|
| Date | |
| Operators | |
| Commit (`git rev-parse HEAD`) | |
| Model SHA-256 (Stage B) | |
| Case file and its `input_sha256` | |
| Stage run (A / B) | |
| Result (`within tolerance` / `discrepancy` / `not completed`) | |
| Files kept (raw data, run folders, photos) | |
| Open discrepancies | |

## What this does not show

- Nothing about a real hand, anatomy, comfort, skin pressure, bracket strength, buckling,
  collision or clearance: griplab does not model them and the bench fixture does not test them.
- Nothing about dynamics, speed or power: the model is static.
- It is not a safety assessment. It must not be used to justify powered testing on a person.
