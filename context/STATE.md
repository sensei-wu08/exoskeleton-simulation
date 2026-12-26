# State

Short status. `docs/PROGRESS.md` is the full record and wins if the two disagree. Only the
coordinator updates this file, after a merge.

**Last updated:** 2026-12-26, on `main` (after PR #16 and PR #17).

## Where things stand

- Plan Tasks 1-20 are done (checkpoints `cp-1` to `cp-5`).
- Latest feature on `main`: coupled sweeps check each actuator's stroke and speed (2026-11-28).
- Stage 1B onboarding (`context/`, sandbox scripts, quality gates, CI) merged in PR #16, and
  machine-local paths removed from `AGENTS.md` in PR #17.
- Latest full local verification: 1,570 passed, 0 skipped, 0 failed with `--require-opensim` on
  2026-12-25 (`chore/remove-local-paths-agents`, merged in PR #17). This is a dated record, not a
  live count.

## Left for a person

| Item | Where |
|---|---|
| Real attachment mapping (G0.2) | mounts in `cases/` are placeholders until this exists |
| Second-computer run | `docs/reproduce.md` |
| Physical review | `docs/physical-review-checklist.md` (every item: not reviewed) |
| Bench check | `docs/bench-protocol.md` |

## Known limits worth remembering

- Every sizing result so far is `synthetic_fixture`: placeholder mounts and placeholder hardware.
- Near the leverage sign change (PIP about 68-70 degrees) a sweep's peak force depends on the pose
  step, because force is torque divided by leverage. A sampled peak there is a lower bound.
- CI has no OpenSim. Green CI does not mean verified on the real model; the local
  `--require-opensim` run does that.
