# Physical review checklist (G11.7)

This is a checklist for a human reviewer. It is **not** a test and nothing in the repo fills it in.

**Why it exists.** The first-case reference is reproduced exactly by the code. That shows the
code repeats the original calculation. It says nothing about whether the contact point, the
attachments or the assumptions are right on a real hand. Matching the reference is not a
substitute for this review. Record the review's findings and open limitations here, separate
from the regression result.

**Status of every item below: not reviewed.** `physical_validation` is `unassessed` in every
result, and it stays so until a human completes this list and says otherwise.

How to use it: for each item, do the check, then fill in Result (`ok` / `finding` / `cannot
check`), Reviewer and Date. Put detail in the Notes line. Do not edit the model, `reference/`
or the case files to make an item pass.

| Reviewer | Date started | Commit reviewed (`git rev-parse HEAD`) | Model SHA-256 |
|---|---|---|---|
| | | | |

## 1. Contact location on `Iphalanx3`

What the first case assumes (`cases/first_case_load_only.json`, `load` block):

| Quantity | Value |
|---|---|
| Body | `Iphalanx3` |
| Contact point, local to the body | `[0.001614, -0.023009, 0.004969]` m |
| Contact point in ground at the first-case pose | `[0.0830159, 0.6217046, 0.1398503]` m (`reference/first-case/first_case_results.json`) |
| Force on the finger | `[0, -1, 0]` N, in the `ground` frame |
| Source label | `first-case provisional contact` |

On this model each phalanx runs along local -y, so the point is 23 mm along the distal phalanx.
`reference/first-case/verification.md` records that contact inspection and approval are still
pending, and that the enlarged screenshot does not isolate the contact marker from the muscle and
path visuals.

Checks:

- [ ] Open the model (and `first_case_preview.osim`, listed in the manifest but not in the repo)
      in the OpenSim GUI at MCP/PIP/DIP = 30/45/20 deg, all other coordinates 0. Find the
      `CASE_CONTACT_CANDIDATE` marker on `/bodyset/Iphalanx3`.
- [ ] Is the point on the surface of the fingertip where the load would really press, and not
      inside the bone or off the finger?
- [ ] Is the point the intended contact for the task (for example a cup grasp), at this pose?
- [ ] Is a 1 N force along ground -y the intended direction of the load on the finger at this
      pose?
- [ ] Is the load frame right for the task: fixed in the world (`ground`) or turning with the
      fingertip (a body frame such as `Iphalanx3`)? These are different loads
      (`cases/first_case_pip_sweep_bodyload.json` vs `cases/first_case_pip_sweep.json`).

| Result | Reviewer | Date |
|---|---|---|
| | | |

Notes:

## 2. Independent moment balance by hand

The code computes `tau_hold = -J^T F` from finite-difference Jacobians. A check that reuses the
same Jacobian proves nothing new. Do this one by hand, from the geometry of the real model.

For a hinge joint with axis direction `a_j` (unit vector, in ground) through point `c_j`, and
contact point `p`, the holding torque on that coordinate is

    tau_hold_j = - a_j . ( (p - c_j) x F )

with the positive direction of the named model coordinate (not an assumed anatomical direction).

Steps:

- [ ] Read, from the model at the first-case pose, the ground position `c_j` and the axis `a_j`
      for `MCP2_flex`, `PIP_flex` and `DIP_flex`, and the contact point `p` in ground. Say which
      tool you used (OpenSim GUI, or another one that does not call griplab).
- [ ] Compute the three torques by hand (or in a spreadsheet).
- [ ] Compare with the reference values: MCP 0.0738791, PIP 0.0541966, DIP 0.0230252 N·m.
- [ ] Optionally, compare `a_j x (p - c_j)` with the stored Jacobian columns
      (`jacobian_columns_m_per_rad` in `reference/first-case/first_case_results.json`, one
      column per coordinate in the order MCP, PIP, DIP). The file's own status line reads
      `PROVISIONAL: contact location and independent moment balance not yet verified`.
- [ ] Check each coordinate is a plain hinge with no coupled or dependent coordinate along the
      chain. If one is, the simple formula does not apply: write down what you did instead.
- [ ] Check the sign of each torque against the direction of the coordinate.

| Quantity | By hand (N·m) | Reference (N·m) | Difference |
|---|---|---|---|
| MCP `MCP2_flex` | | 0.0738791 | |
| PIP `PIP_flex` | | 0.0541966 | |
| DIP `DIP_flex` | | 0.0230252 | |

For orientation only: `tests/core/test_demand.py::test_independent_moment_balance_at_general_pose`
does a moment balance on the analytic planar finger. It is an automated test of the maths, not a
check of the real model's geometry.

| Result | Reviewer | Date |
|---|---|---|
| | | |

Notes:

## 3. Attachment plausibility on real anatomy

The only attachments in the repo are placeholders. They are labelled `synthetic_fixture`, and
they are arbitrary development seeds, not validated anatomical mounts. On this model dorsal is
local -x. The seeds below are in `cases/first_case_coupled_synthetic.json`; `pip-dorsal` is also
in `cases/first_case_pip_synthetic.json` and the sweep cases.

| Candidate | A body, local point (m) | B body, local point (m) | Source |
|---|---|---|---|
| `mcp-dorsal` | `metacarpal2` `[-0.014, -0.05, 0.045]` | `Iphalanx1` `[-0.01, -0.015, 0.008]` | `synthetic_fixture` |
| `pip-dorsal` | `Iphalanx1` `[-0.0095, -0.03, 0.008]` | `Iphalanx2` `[-0.01, -0.012, 0.0]` | `synthetic_fixture` |
| `dip-dorsal` | `Iphalanx2` `[-0.008, -0.018, 0.004]` | `Iphalanx3` `[-0.006, -0.008, 0.0]` | `synthetic_fixture` |

Checks, for each seed (and later for any real mount):

- [ ] Are A and B on the outside (dorsal side) of the finger segments they name, not inside bone
      or in free space?
- [ ] Could a real bracket sit at each point, and stay fixed to its segment without slipping?
- [ ] Does the straight line from A to B stay outside the finger through the whole range of
      motion, or does it pass through the finger? (Collision and clearance are not modelled.)
- [ ] Is the leverage sign plausible: does the actuator move the joint in the intended direction
      when pushing? Where does the force change direction (README: `pip-dorsal` changes at about
      PIP 70 deg), and is the near-zero-leverage region reachable in use?
- [ ] Decision: keep as a development seed only, or replace with real mounting data (G0.2).
      Record the real body and frame names and the measured points.

| Seed | Result | Reviewer | Date |
|---|---|---|---|
| `mcp-dorsal` | | | |
| `pip-dorsal` | | | |
| `dip-dorsal` | | | |

Notes:

## 4. Support assumptions

Every case in `cases/` sets `"supports": "ideal fixed supports on all non-target coordinates"`,
zero human contribution (`human_contribution_Nm` 0) and 100% of the external-load demand given to
the device (`assist_fraction` 1.0). These are values chosen per case file, not fixed by the code;
a case could set others.

- [ ] For the first case: only `PIP_flex` is a target. The other nine independent coordinates are
      held fixed by ideal supports that can carry any torque. Is that acceptable for this task?
- [ ] Say what holds each non-target joint on a real hand, and whether it could carry the
      torque the actuator puts on it.
- [ ] Coupled runs report the actuator torque on non-target coordinates as `support_torque_Nm`
      and do not judge it. On the placeholder three-mount case it is about 0.0475 N·m on
      `MCP2_lateral` (user guide, "Warnings you can ignore"). Is a load of that size on that coordinate plausible?
- [ ] Is zero human contribution the right scenario to review, or should a human share be set?
- [ ] Are the excluded effects acceptable for this task: hand weight, inertia, muscle force,
      passive force and the cup contact solver (`scope.exclusions`)? The model's masses and
      inertias are all zero, so there is no dynamics.

| Result | Reviewer | Date |
|---|---|---|
| | | |

Notes:

## 5. The six unmodelled checks

These six checks are not modelled. The code lists them as `UNMODELLED` in
`src/griplab/core/feasibility.py`, and every candidate result carries each one as `unassessed`
with reason `not_modelled`. They never decide the modelled feasibility, and none has been
evaluated. A `feasible` verdict means "the modelled checks pass" and nothing more.

| # | Check | Question for the reviewer | Result | Reviewer | Date |
|---|---|---|---|---|---|
| 1 | `collision` | Does the actuator, its brackets or its cable hit the finger, hand, the other fingers or the held object in any pose of the range? | | | |
| 2 | `clearance` | Is there enough room for the actuator body and its full stroke at every pose, with the finger and the object in place? | | | |
| 3 | `buckling` | Can the actuator and its pin joints carry the compressive (push) force at the installed length without buckling? | | | |
| 4 | `bracket_strap_loads` | Can each bracket, strap and fixing carry the end force and the support reaction without slipping or failing? | | | |
| 5 | `skin_pressure` | Is the contact pressure under each bracket and strap acceptable for the wearer, at the force and area involved? | | | |
| 6 | `comfort` | Is the device acceptable to wear and use at this pose, force and duration? | | | |

`report.json` lists the same six checks under `unmodelled_checks` in every report, including one
with no candidates, each `unassessed` with reason `not_modelled`. The case's `scope.exclusions`
(hand weight, inertia, muscle force, passive force, cup contact solver) are listed separately under
`scope_exclusions`, also `unassessed` with reason `not_modelled`. Those are modelling exclusions for
the demand; they are covered by item 4 above. On a coupled motion sweep each actuator's stroke
and speed are checked over the whole motion (`stroke:<id>` and `speed:<id>` on every pose); they
cover the modelled length range and speed only, not the physical items above.

## Findings and open limitations

Record these separately from any regression result. One row per finding; keep unresolved items
open.

| # | Item | Finding | Severity (reviewer's own) | Open / closed | Date |
|---|---|---|---|---|---|
| | | | | | |
| | | | | | |
| | | | | | |

## Sign-off

This review does not approve powered testing on a person, and does not validate the simulation,
select a motor or establish safety. Those need separate work.

| Overall review result (`complete` / `incomplete`) | Reviewer | Date |
|---|---|---|
| | | |
