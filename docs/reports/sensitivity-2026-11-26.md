# Sensitivity report

- Date (UTC): 2026-11-26
- Backend: opensim (OpenSim kinematics on the Wrist_Model)
- Model path: `C:\Users\michael\Michael Doc\All Coding\Claude code\Prosthetics_research\Simulation - prosthetics y1\wrist.osim`
- Model SHA-256: `b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa` (hash check against the case's pinned hash: match)
- OpenSim version: 4.6-2026-03-31-d6972f9e6
- Git commit: f0e36be810053a8e3cc75aa78da15cfeb6d962a1 (working tree clean)
- Cases: one pose `cases/first_case_pip_synthetic.json` (`wrist-pip-static-001`, candidate `pip-dorsal`); sweep `cases/first_case_pip_sweep.json` (`wrist-pip-sweep-001`, 20 poses)
- Source labels: backend result `computed`; attachment points `synthetic_fixture` (placeholders, not real mounting data); hardware profile synthetic-actuator-v0 (synthetic_test_only) (invented ratings); load `first-case provisional contact`. The forces and verdicts below are therefore labelled `synthetic_fixture`, not `computed`: only the kinematics (holding torque, R) come from the OpenSim model, and every attachment point and rating is a placeholder.
- Scope: this is a numerical and assumption sensitivity of a static model, not a physical validation. It is not a safety, motor-selection or powered-testing result; physical_validation stays unassessed.

## Numerical sensitivity

Numerical settings change while every physical input stays at the case value. A change here means the answer depends on a numerical choice, not on the hand or the actuator.

### Derivative step

Case `wrist-pip-static-001`, candidate `pip-dorsal`, one pose. A step value s is run as the pair (2s, s) rad: the fine step s is the one used for the demand and for the actuator R, the coarse step 2s is the stability check. The default pair is (1e-05, 5e-06) rad, so s = 5e-06 reproduces the default exactly. A step whose two torques disagree beyond the step-check tolerance fails the pose; its row then shows the failure and its reason, not a number.

| Input | Output | Value | Change | Relative change | Note |
| --- | --- | --- | --- | --- | --- |
| default (base) | PIP_flex holding torque (N·m) | 0.0541966 | - | - | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| default (base) | actuator transmission R at PIP_flex (m/rad) | 0.00363511 | - | - | R vs dL/dq check pass |
| step 0.0001 rad | PIP_flex holding torque (N·m) | 0.0541966 | -7.99361e-11 | -1.475e-07 % | derivative-step check pass (over all demand coordinates, worst element: MCP2_flex; torque difference 3.7e-10 ≤ its allowance 8.39e-06 N·m) |
| step 0.0001 rad | actuator transmission R at PIP_flex (m/rad) | 0.00363511 | -3.82101e-12 | -1.051e-07 % | R vs dL/dq check pass |
| step 1e-05 rad | PIP_flex holding torque (N·m) | 0.0541966 | 1.11022e-11 | 2.049e-08 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 5.55e-12 ≤ its allowance 3.3e-06 N·m) |
| step 1e-05 rad | actuator transmission R at PIP_flex (m/rad) | 0.00363511 | -9.58665e-13 | -2.637e-08 % | R vs dL/dq check pass |
| step 5e-06 rad | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| step 5e-06 rad | actuator transmission R at PIP_flex (m/rad) | 0.00363511 | 0 | 0 % | R vs dL/dq check pass |
| step 1e-06 rad | PIP_flex holding torque (N·m) | 0.0541966 | 2.22045e-11 | 4.097e-08 % | derivative-step check pass (over all demand coordinates, worst element: PIP_flex; torque difference 2.78e-11 ≤ its allowance 6.42e-06 N·m) |
| step 1e-06 rad | actuator transmission R at PIP_flex (m/rad) | 0.00363511 | 2.46956e-11 | 6.794e-07 % | R vs dL/dq check pass |
| step 1e-07 rad | PIP_flex holding torque (N·m) | 0.0541966 | 1.33227e-10 | 2.458e-07 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 2.78e-10 ≤ its allowance 3.3e-06 N·m) |
| step 1e-07 rad | actuator transmission R at PIP_flex (m/rad) | 0.00363511 | -8.05178e-11 | -2.215e-06 % | R vs dL/dq check pass |

### Pose-sampling refinement

Case `wrist-pip-sweep-001`: the sweep as written (PIP_flex 0 to 90 deg, step 5 deg) against the same sweep with the step divided by 2 and by 4, through `sampling_sensitivity`. Peak force is the maximum |force| over every pose of the run; stroke is the length range max(L) − min(L). The value is the finer run's, the change is against the coarse run. Note: discrete samples only; no continuous-motion guarantee; a finer grid is still a sample, not proof that no peak is missed.

| Input | Output | Value | Change | Relative change | Note |
| --- | --- | --- | --- | --- | --- |
| pose sampling x2 | pip-dorsal: peak force (N) | 339.766 | 110.951 | 48.49 % | coarse 228.815; 20 poses coarse, 38 fine |
| pose sampling x2 | pip-dorsal: stroke (m) | 0.00617803 | 1.61292e-06 | 0.02611 % | coarse 0.00617642; 20 poses coarse, 38 fine |
| pose sampling x4 | pip-dorsal: peak force (N) | 1442.19 | 1213.38 | 530.3 % | coarse 228.815; 20 poses coarse, 74 fine |
| pose sampling x4 | pip-dorsal: stroke (m) | 0.00617935 | 2.9303e-06 | 0.04744 % | coarse 0.00617642; 20 poses coarse, 74 fine |

- x2, `pip-dorsal`: force direction changes at: coarse run grid-0015 (PIP_flex 70 deg); fine run grid-0029 (PIP_flex 70 deg). New direction-change poses in the fine run (not bracketed by any coarse change interval): none. New zero-leverage poses: none.
- x4, `pip-dorsal`: force direction changes at: coarse run grid-0015 (PIP_flex 70 deg); fine run grid-0056 (PIP_flex 68.75 deg). New direction-change poses in the fine run (not bracketed by any coarse change interval): none. New zero-leverage poses: none.

### Residual tolerance

Case `wrist-pip-sweep-001` (PIP_flex 0 to 90 deg, step 5 deg; 20 poses). The verdict of a pose is its candidate's feasibility, the solver's direction (push, pull, none or unknown) and the reasons behind them. The counts are per pose, not the motion-wide verdict; the motion-wide verdict is the candidate's feasibility over the whole run and is given beside them. Default run (residual tolerance 1e-06 N·m, near-zero R 1e-06 m/rad): [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible.

- residual tolerance 1e-08 N·m: [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible; no verdict changes from the default
- residual tolerance 1e-06 N·m (the default value): [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible; no verdict changes from the default
- residual tolerance 0.0001 N·m: [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible; no verdict changes from the default

### Near-zero R threshold

Same case and verdict definition; only the near-zero R threshold changes. An actuator whose |R| at the target coordinate is below the threshold has no usable leverage there (force unknown, reason zero_leverage).

- near-zero R threshold 1e-08 m/rad: [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible; no verdict changes from the default
- near-zero R threshold 1e-06 m/rad (the default value): [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible; no verdict changes from the default
- near-zero R threshold 0.0001 m/rad: [pip-dorsal] verdicts: 20 poses: 14 feasible, 6 infeasible; solver direction: 15 push, 5 pull; motion-wide verdict: infeasible; no verdict changes from the default

## Physical-assumption sensitivity

Case `wrist-pip-static-001`, pose `ref` (elbow_flexion 0, pro_sup 0, MCP2_lateral 0, MCP2_flex 30, PIP_flex 45, DIP_flex 20, thumb_abd 0, thumb_flex 0, deviation 0, flexion 0; deg). Load on `Iphalanx3` at local (0.001614, -0.023009, 0.004969) m, force (0.0, -1.0, 0.0) N in frame 'ground' (source: first-case provisional contact). Candidate `pip-dorsal` (source synthetic_fixture): A on Iphalanx1 at local (-0.0095, -0.03, 0.008) m, B on Iphalanx2 at local (-0.01, -0.012, 0.0) m. Each row changes one assumption of this case and re-runs the whole pipeline.

Outputs: the force the actuator must supply on the target coordinate (positive is push, negative is pull), and the holding torque of PIP_flex. The assist torque is assist fraction x (holding torque - human contribution) = 1 x (holding - 0.0 N·m) = 0.0541966 N·m at the default. The holding torque depends on the load and the pose only, so an attachment change leaves it unchanged. The verdict in each force note is judged against: synthetic hardware, synthetic mount.

| Input | Output | Value | Change | Relative change | Note |
| --- | --- | --- | --- | --- | --- |
| default (base) | Required actuator force (N) | 14.9092 | - | - | push; feasible — synthetic mount, synthetic hardware |
| default (base) | PIP_flex holding torque (N·m) | 0.0541966 | - | - | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment A +1 mm along local x | Required actuator force (N) | 16.7947 | 1.88545 | 12.65 % | push; feasible — synthetic mount, synthetic hardware |
| attachment A +1 mm along local x | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment A -1 mm along local x | Required actuator force (N) | 13.4369 | -1.47233 | -9.875 % | push; feasible — synthetic mount, synthetic hardware |
| attachment A -1 mm along local x | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment A +1 mm along local y | Required actuator force (N) | 15.4743 | 0.565052 | 3.79 % | push; feasible — synthetic mount, synthetic hardware |
| attachment A +1 mm along local y | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment A -1 mm along local y | Required actuator force (N) | 14.3575 | -0.551682 | -3.7 % | push; feasible — synthetic mount, synthetic hardware |
| attachment A -1 mm along local y | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment A +1 mm along local z | Required actuator force (N) | 14.9152 | 0.00596796 | 0.04003 % | push; feasible — synthetic mount, synthetic hardware |
| attachment A +1 mm along local z | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment A -1 mm along local z | Required actuator force (N) | 14.9149 | 0.00573397 | 0.03846 % | push; feasible — synthetic mount, synthetic hardware |
| attachment A -1 mm along local z | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment B +1 mm along local x | Required actuator force (N) | 17.4101 | 2.5009 | 16.77 % | push; feasible — synthetic mount, synthetic hardware |
| attachment B +1 mm along local x | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment B -1 mm along local x | Required actuator force (N) | 13.084 | -1.82518 | -12.24 % | push; feasible — synthetic mount, synthetic hardware |
| attachment B -1 mm along local x | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment B +1 mm along local y | Required actuator force (N) | 13.9098 | -0.999353 | -6.703 % | push; feasible — synthetic mount, synthetic hardware |
| attachment B +1 mm along local y | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment B -1 mm along local y | Required actuator force (N) | 16.0052 | 1.09599 | 7.351 % | push; feasible — synthetic mount, synthetic hardware |
| attachment B -1 mm along local y | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment B +1 mm along local z | Required actuator force (N) | 14.9149 | 0.005734 | 0.03846 % | push; feasible — synthetic mount, synthetic hardware |
| attachment B +1 mm along local z | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| attachment B -1 mm along local z | Required actuator force (N) | 14.9152 | 0.00596799 | 0.04003 % | push; feasible — synthetic mount, synthetic hardware |
| attachment B -1 mm along local z | PIP_flex holding torque (N·m) | 0.0541966 | 0 | 0 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.11e-11 ≤ its allowance 3.3e-06 N·m) |
| load magnitude x0.5 | Required actuator force (N) | 7.4546 | -7.4546 | -50 % | push; feasible — synthetic mount, synthetic hardware |
| load magnitude x0.5 | PIP_flex holding torque (N·m) | 0.0270983 | -0.0270983 | -50 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 5.55e-12 ≤ its allowance 2.15e-06 N·m) |
| load magnitude x2 | Required actuator force (N) | 29.8184 | 14.9092 | 100 % | push; infeasible [force_limit_exceeded] — synthetic mount, synthetic hardware |
| load magnitude x2 | PIP_flex holding torque (N·m) | 0.108393 | 0.0541966 | 100 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 2.22e-11 ≤ its allowance 5.61e-06 N·m) |
| load direction rotated +10 deg about ground z | Required actuator force (N) | 14.3942 | -0.51495 | -3.454 % | push; feasible — synthetic mount, synthetic hardware |
| load direction rotated +10 deg about ground z | PIP_flex holding torque (N·m) | 0.0523247 | -0.0018719 | -3.454 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.09e-11 ≤ its allowance 3.29e-06 N·m) |
| load direction rotated -10 deg about ground z | Required actuator force (N) | 14.9711 | 0.0619412 | 0.4155 % | push; feasible — synthetic mount, synthetic hardware |
| load direction rotated -10 deg about ground z | PIP_flex holding torque (N·m) | 0.0544218 | 0.000225163 | 0.4155 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 1.09e-11 ≤ its allowance 3.24e-06 N·m) |
| contact point +1 mm along local x | Required actuator force (N) | 14.9164 | 0.00722118 | 0.04843 % | push; feasible — synthetic mount, synthetic hardware |
| contact point +1 mm along local x | PIP_flex holding torque (N·m) | 0.0542229 | 2.62498e-05 | 0.04843 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 5.55e-12 ≤ its allowance 3.31e-06 N·m) |
| contact point -1 mm along local x | Required actuator force (N) | 14.902 | -0.00722117 | -0.04843 % | push; feasible — synthetic mount, synthetic hardware |
| contact point -1 mm along local x | PIP_flex holding torque (N·m) | 0.0541704 | -2.62498e-05 | -0.04843 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 5.55e-12 ≤ its allowance 3.3e-06 N·m) |
| contact point +1 mm along local y | Required actuator force (N) | 14.6344 | -0.274782 | -1.843 % | push; feasible — synthetic mount, synthetic hardware |
| contact point +1 mm along local y | PIP_flex holding torque (N·m) | 0.0531978 | -0.000998862 | -1.843 % | derivative-step check pass (over all demand coordinates, worst element: MCP2_flex; torque difference 5.55e-12 ≤ its allowance 8.29e-06 N·m) |
| contact point -1 mm along local y | Required actuator force (N) | 15.184 | 0.274782 | 1.843 % | push; feasible — synthetic mount, synthetic hardware |
| contact point -1 mm along local y | PIP_flex holding torque (N·m) | 0.0551955 | 0.000998862 | 1.843 % | derivative-step check pass (over all demand coordinates, worst element: PIP_flex; torque difference 1.11e-11 ≤ its allowance 6.52e-06 N·m) |
| contact point +1 mm along local z | Required actuator force (N) | 14.9092 | 3.05416e-09 | 2.049e-08 % | push; feasible — synthetic mount, synthetic hardware |
| contact point +1 mm along local z | PIP_flex holding torque (N·m) | 0.0541966 | 1.11022e-11 | 2.049e-08 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 5.55e-12 ≤ its allowance 3.3e-06 N·m) |
| contact point -1 mm along local z | Required actuator force (N) | 14.9092 | 3.05416e-09 | 2.049e-08 % | push; feasible — synthetic mount, synthetic hardware |
| contact point -1 mm along local z | PIP_flex holding torque (N·m) | 0.0541966 | 1.11022e-11 | 2.049e-08 % | derivative-step check pass (over all demand coordinates, worst element: DIP_flex; torque difference 5.55e-12 ≤ its allowance 3.3e-06 N·m) |
