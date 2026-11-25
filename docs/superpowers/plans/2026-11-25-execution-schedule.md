# griplab execution schedule

This schedule splits `2026-11-25-griplab-backend.md` (Tasks 1–20) into separate work sessions, so the build is never one continuous effort. Each session starts fresh, does a fixed slice of work, and stops at a clean point. Tests pass, work is committed and progress is recorded, so the next session can pick up with no chat history.

## Sessions

| # | Stage | Tasks | Ends with | Your part |
|---|---|---|---|---|
| S0 | Prep | none | The final review is fixed and the plan approved | Choose the execution method; approve creating the `griplab` env |
| S1 | M0 | 1–5 | Env, scaffold, units, case input, kinematics, demand; **CP1**, tag `cp-1` | Read the CP1 findings |
| S2 | M0 | 6–9 | Model load, audit, OpenSim backend, **reference torques reproduced** | None |
| S3 | M0 | 10–11 | Report bundle and CLI; **CP2**, tag `cp-2`. **M0 done.** | Try `griplab run cases/first_case_load_only.json` yourself (optional) |
| S4 | M1 | 12–14 | Geometry/leverage, force solver, limit checks (pure maths) | None |
| S5 | M1 | 15–16 | End-to-end mounting run plus OpenSim actuator cross-check; **CP3**, tag `cp-3`. **M1 done.** | Look at the `pip-dorsal` result (~+14.9 N push, synthetic) |
| S6 | M2 | 17–18 | Sweeps (ground and body load), direction flips, ranking; **CP4**, tag `cp-4`. **M2 done.** | Look at the sweep `series.csv` |
| S7 | M3 | 19 | Coupled multi-joint solver | None |
| S8 | V | 20 | Sensitivity report, reproduction and bench docs, traceability; **CP5**, tag `cp-5`. **All done.** | G11.6 second machine, G11.7 physical review, G11.8 bench |

You can split any session further at a task boundary. Never split in the middle of a task.

The order is fixed: each session depends on the previous one's code. S4 is the only exception. It is pure maths and could start right after S1, but keeping the order is simpler.

## Rules for every session

**Start**
1. Open Claude Code in `griplab/` so that `CLAUDE.md` and `AGENTS.md` load.
2. Use this prompt: *"Continue the griplab plan. Read docs/PROGRESS.md, then do session S<n> (Tasks a–b) of docs/superpowers/plans/2026-11-25-execution-schedule.md."*
3. Before new work, Claude runs `git log --oneline -5`, `git tag` and the full test suite, to confirm the starting state matches `PROGRESS.md`.

**During**
- Follow the plan's tasks and the chosen execution method.
- Commit after each task. A task is complete only when its tests pass.

**Stop** (only at a task boundary)
1. Run the full suite with `--require-opensim` and record the real pass/skip/fail counts.
2. Tick the finished task checkboxes in the plan.
3. Update `docs/PROGRESS.md` with:
   - the date;
   - the session number;
   - the tasks done;
   - the test counts;
   - the last commit or tag;
   - the next task;
   - any open findings or decisions for Michael.
4. Commit: `docs: progress after S<n>`.

**If a session runs out of room or time:** stop at the last completed task. Update `PROGRESS.md` to say which task comes next. Never leave a half-written task uncommitted. Discard partial work, or keep it on a clearly named WIP commit, and say which in `PROGRESS.md`.

**If something blocks** (a failing checkpoint, a missing decision, an environment problem): stop and record the blocker in `PROGRESS.md`. Ask Michael. Do not work around it.

## Where the state lives

- **Git history and tags** (`cp-1` … `cp-5`): what is built and reviewed.
- **Plan checkboxes:** which steps are done.
- **`docs/PROGRESS.md`:** a short session log and what comes next. It is created in S1.
- **Chat history:** not needed. Each session must work without it.
