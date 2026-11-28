# Traceability: task sheet to code and tests

One row per item of the Grip Lab task sheet (`Grip_Lab_Team_Tasks.xlsx`, sheet "Tasks"), G0.1 to
G11.8: 77 items. For each: the plan task that covers it, the files that implement it, and
existing tests that exercise it.

Note: the T-numbers (T1 to T20) refer to the task numbers of the local, git-ignored plan (`docs/superpowers/plans/`), which a fresh clone does not have.

How to read it:

- **Task** is the plan task number (`T3` = Task 3, and so on; see the plan's "Sheet coverage"
  table).
- **Files** are under `src/griplab/` unless a path starts with `cases/`, `docs/`, `env/`,
  `reference/` or `tests/`. Tests are `file::test_name`, with the file path relative to
  `tests/` (a name starting `core/` is under `tests/core/`, and one starting `osim/` is under
  `tests/osim/`). Every test name here was checked against the repo.
- **Human** is `human` where the item needs a person and cannot be shown by code. `partly human: ...`
  says which part still needs a person. `-` means the item is shown by tests and files alone.
- A test is evidence that a rule holds, not that the physics is right. `physical_validation` is
  `unassessed` in every result, and nothing here is a validated simulation, motor selection or
  safety result.
- The G0 items are drafts on the sheet ("Draft ready"). Whether the project owner approves each draft
  is a sign-off that this file does not record.
- The sensitivity report (plan Task 20) is `sensitivity.py::run_report`, run by
  `scripts/sensitivity_report.py`; its generated output is `docs/reports/sensitivity-2026-11-26.md`
  and its tests are in `tests/test_sensitivity_report.py`.
- Running everything: `python -m pytest -v --require-opensim` (needs `GRIPLAB_MODEL`). The passed
  count is the count `pytest --collect-only -q --require-opensim` reports at this commit, with 0
  skipped. The README "Last verified" line is a dated record, not the reference.

## G0: scope and data contract

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G0.1 First-case scope | T3, T5 | `cases/first_case_load_only.json`, `core/case.py`, `core/demand.py` | `core/test_case.py::test_first_case_parses_with_exact_values`; `core/test_demand.py::test_assumptions_copied_verbatim`; `test_reference.py::test_reference_applies_to_first_case` | - |
| G0.2 Direct-actuator assumptions | T3, T12, T15 | `cases/first_case_pip_synthetic.json`, `cases/first_case_coupled_synthetic.json`, `core/actuator.py`, `tests/fixtures/seeds.py` | `test_seeds.py::test_pip_synthetic_case_carries_the_seed_numbers_unchanged`; `test_coupled_pipeline.py::test_the_coupled_case_file_carries_the_dorsal_seeds_unchanged`; `core/test_actuator.py::test_same_body_rejected`; `test_cli.py::test_first_case_synthetic_mount_runs_with_honest_labels` | **human**: the real body and frame mapping and real attachment points. The repo has only `synthetic_fixture` placeholders; see `physical-review-checklist.md` item 3 |
| G0.3 Required fields and defaults | T3 | `core/case.py`, `core/parsing.py`, `core/units.py` | `core/test_case.py::test_missing_top_level_key`; `core/test_case.py::test_rejects_nan_and_duplicate_keys`; `core/test_case.py::test_tolerances_override_and_defaults`; `core/test_case.py::test_hardware_mm_converted_and_consistency`; `core/test_case.py::test_min_length_above_max_rejected`; `core/test_case.py::test_null_rating_stays_none` | - (numerical thresholds approved as final by the project owner on 2026-11-26, after the threshold sensitivity in `docs/reports/sensitivity-2026-11-26.md`). The synthetic hardware limits are placeholders, not a selected product |
| G0.4 Units and frames | T2, T4, T8 | `core/units.py`, `core/backend.py`, `core/analytic.py`, `osim/backend.py` | `core/test_states_units.py::test_deg_to_rad_and_mm_to_m`; `core/test_case.py::test_mm_attachment_converted`; `core/test_case.py::test_rad_pose_unit_not_converted`; `core/test_analytic.py::test_planar_point_and_vector_transform`; `osim/test_backend.py::test_vector_rotates_point_translates`; `core/test_demand.py::test_body_frame_load_rotates_with_finger` | - |
| G0.5 Signs | T12, T13, T16 | `core/actuator.py`, `core/solver1d.py`, `osim/component.py` | `core/test_actuator.py::test_endpoint_forces_equal_opposite_and_effect_equals_R_f`; `core/test_solver1d.py::test_planar_pull_required`; `core/test_solver1d.py::test_push_required`; `osim/test_component.py::test_installed_actuator_sign_and_scaling`; `osim/test_component.py::test_negative_control_reverses` | - |
| G0.6 Unknown, error and result states | T2, T10, T11, T14 | `core/states.py`, `core/feasibility.py`, `results.py`, `cli.py` | `core/test_states_units.py::test_enum_values_are_contract_strings`; `core/test_states_units.py::test_reason_members_exact_and_lowercase_values`; `core/test_feasibility.py::test_unknown_limit_is_unassessed_never_pass`; `test_pipeline.py::test_load_unknown_is_a_demand_not_an_error`; `test_cli.py::test_exit_code_for_reason` | - |
| G0.7 Result fields and reference separation | T10 | `report.py`, `results.py`, `reference.py` | `test_report.py::test_build_report_from_runresult`; `test_report.py::test_snapshot_and_hash`; `test_report.py::test_reference_comparison_with_check_and_record`; `test_cli.py::test_report_records_run_id_and_utc_timestamps`; `test_pipeline.py::test_per_pose_rows_regression_row_takes_the_runs_source_not_reference` | - |

## G1: standalone Python and OpenSim environment

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G1.1 Supported runtime | T1 | `env/griplab-win-64.lock.txt`, `env/exo-opensim-win-64.lock.txt`, `pyproject.toml`, README "Quick start", `osim/environment.py` | `osim/test_environment.py::test_expected_opensim_version`; `osim/test_environment.py::test_version_matches`; `osim/test_environment.py::test_version_does_not_match`; `osim/test_model.py::test_wrong_opensim_version_is_classified`; `test_version_note.py::test_the_real_lockfile_parses` | - (Windows, Python 3.12, OpenSim 4.6 only; nothing else is claimed) |
| G1.2 Pin and smoke-test | T1, T6 | `env/griplab-win-64.lock.txt`, `cli.py` (`smoke`), `osim/model.py` | `test_cli.py::test_smoke_prints_identity_and_counts`; `test_cli.py::test_smoke_expected_hash_match`; `osim/test_model.py::test_real_model_loads_and_source_unchanged` | partly human: "a clean environment" means a second machine: `reproduce.md` (G11.6) |
| G1.3 Model assets and identity | T6 | `osim/model.py`, `osim/environment.py`, `reference/first-case/wrist-model-manifest.json` | `osim/test_environment.py::test_file_hash`; `osim/test_environment.py::test_identity_has_all_keys_and_known_values`; `osim/test_model.py::test_loaded_model_fields`; `osim/test_model.py::test_missing_geometry_listed_from_xml`; `test_reference_archive.py::test_reference_files_match_manifest_hashes` | - |
| G1.4 Audit model structure | T7 | `osim/audit.py`, `cli.py` (`audit`) | `osim/test_audit.py::test_audit_wrist_model`; `osim/test_audit.py::test_audit_json_round_trip_has_no_nan`; `osim/test_audit.py::test_suitability_all_zero_dynamics_unsupported`; `test_cli.py::test_audit_writes_json` | - |
| G1.5 Isolate each run from the source model | T6, T7 | `osim/model.py`, `osim/audit.py`, `osim/component.py` | `osim/test_model.py::test_real_model_loads_and_source_unchanged`; `osim/test_model.py::test_real_model_siblings_not_written`; `osim/test_model.py::test_load_writes_no_opensim_log_into_cwd`; `osim/test_component.py::test_source_model_unchanged_and_no_duplicate`; `test_cli.py::test_audit_refuses_to_overwrite_the_model` | - |
| G1.6 Classify loading failures | T6 | `osim/model.py`, `core/states.py` | `osim/test_model.py::test_missing_model_is_classified`; `osim/test_model.py::test_hash_mismatch_blocks_by_default`; `osim/test_model.py::test_wrong_opensim_version_is_classified`; `osim/test_model.py::test_real_model_missing_geometry_becomes_warnings_not_error`; `osim/test_model.py::test_garbage_file_is_parse_error`; `osim/test_backend.py::test_unknown_body_real_model` | - |

## G2: pose and coordinate-transform adapter

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G2.1 Apply an explicit pose | T4, T8 | `osim/backend.py`, `core/analytic.py`, `core/backend.py` | `osim/test_backend.py::test_ten_independent_coordinates`; `osim/test_backend.py::test_missing_coordinate_rejected`; `core/test_states_units.py::test_deg_to_rad_and_mm_to_m`; `core/test_case.py::test_rad_pose_unit_not_converted`; `test_pipeline.py::test_each_pose_starts_from_its_own_values`; `test_pipeline.py::test_preflight_refuses_a_misspelt_pose_coordinate_before_any_pose_runs`; `test_pipeline.py::test_preflight_leaves_an_omitted_coordinate_and_an_out_of_range_value_to_the_pose`; `test_cli.py::test_cli_pose_typo_exits_2`; `test_cli.py::test_cli_pose_range_varying_an_unknown_coordinate_exits_2_naming_the_base_pose` | - |
| G2.2 Verify the assembled pose | T4, T8 | `core/kinematics.py` (`verify_readback`), `osim/backend.py` | `core/test_kinematics.py::test_verify_readback_raises_on_mismatch`; `osim/test_backend.py::test_assembly_mismatch_on_constrained_copy`; `osim/test_backend.py::test_raw_assembly_exception_is_classified`; `osim/test_backend.py::test_out_of_range_rejected_not_clamped` | - |
| G2.3 Transform points and vectors | T4, T8 | `osim/backend.py`, `core/analytic.py` | `core/test_analytic.py::test_planar_point_and_vector_transform`; `osim/test_backend.py::test_vector_rotates_point_translates`; `osim/test_backend.py::test_reference_contact_point` | - |
| G2.4 Point-position derivatives | T4, T8 | `core/kinematics.py` (`jacobian_columns`), `osim/backend.py` | `core/test_kinematics.py::test_jacobian_columns_rotating_point`; `core/test_analytic.py::test_numeric_jacobian_matches_analytic`; `osim/test_backend.py::test_jacobian_matches_finite_difference_of_point`; `osim/test_backend.py::test_jacobian_at_pip_90_real_model` | - |
| G2.5 Coordinate dependencies | T4, T8 | `osim/backend.py`, `core/backend.py`, `pipeline.py` (pre-flight) | `osim/test_backend.py::test_dependent_coordinate_rejected`; `osim/test_backend.py::test_locked_coordinate_rule_on_copy`; `osim/test_backend.py::test_dependent_coordinate_as_target_rejected`; `test_pipeline.py::test_preflight_dependent_coordinate`; `osim/test_backend.py::test_preflight_refuses_a_dependent_pose_coordinate`; `core/test_demand.py::test_dependent_demand_coordinate_reports_scope_path` | - |
| G2.6 Restore state after perturbations | T4, T8 | `osim/backend.py`, `core/analytic.py`, `pipeline.py` | `osim/test_backend.py::test_state_restored_and_order_independent`; `osim/test_backend.py::test_pose_restored_after_failure_mid_perturbation`; `osim/test_backend.py::test_save_and_restore_state_is_bit_exact_including_dependent_coordinates`; `core/test_analytic.py::test_pose_restored_and_order_independent`; `test_pipeline.py::test_exact_state_is_restored_before_every_candidate_and_after_the_last` | - |

## G3: external-load and assistance torque

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G3.1 Port the numerical helpers | T4 | `core/kinematics.py`, `reference/first-case/wrist_first_case_gui_v2.py` (preserved, unchanged) | `core/test_kinematics.py::test_jacobian_columns_two_coordinates_shape_and_values`; `core/test_kinematics.py::test_holding_torques_is_minus_J_times_F`; `test_reference_archive.py::test_reference_files_match_manifest_hashes` | - |
| G3.2 External-load holding torque | T5 | `core/demand.py`, `core/kinematics.py` | `core/test_demand.py::test_planar_holding_equals_lever_arms`; `core/test_demand.py::test_assistance_follows_target_order`; `core/test_demand.py::test_body_frame_load_rotates_with_finger` | - |
| G3.3 Reproduce the first-case reference | T5, T9 | `reference.py`, `reference/first-case/first_case_results.json`, `cases/first_case_load_only.json` | `osim/test_first_case_reproduction.py::test_first_case_reproduced_on_local_model`; `test_reference.py::test_reference_applies_to_first_case`; `test_reference.py::test_other_pose_not_applicable`; `test_pipeline.py::test_first_case_gets_a_passing_reference_check`; `test_cli.py::test_real_reference_regression_is_visible_in_the_cli` | - |
| G3.4 Separate demand from assistance | T5 | `core/demand.py` | `core/test_demand.py::test_human_contribution_subtracted`; `core/test_demand.py::test_assumptions_copied_verbatim`; `core/test_demand.py::test_assistance_follows_target_order` | - |
| G3.5 Preserve unresolved contributions | T5 | `core/demand.py`, `core/solver1d.py` | `core/test_demand.py::test_unknown_human_contribution_stays_unresolved`; `core/test_demand.py::test_missing_human_contribution_stays_unresolved`; `core/test_demand.py::test_partially_unresolved_assistance_carries_reason`; `core/test_solver1d.py::test_unresolved_assistance` | - |
| G3.6 Verify torque calculations | T5, T9, T20 | `core/demand.py`, `core/kinematics.py`, `sensitivity.py::run_report` | `core/test_demand.py::test_zero_double_reverse_load_scaling`; `core/test_demand.py::test_independent_moment_balance_at_general_pose`; `core/test_demand.py::test_result_uses_fine_step_not_coarse`; `core/test_kinematics.py::test_step_check_pass_name_and_value`; `test_sensitivity_report.py::test_sensitivity_report_analytic_sections` | partly human: an independent moment balance on the **real** model is `physical-review-checklist.md` item 2. The scaling checks reuse the same Jacobian and are not physical validation |

## G4: direct-actuator geometry and transmission

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G4.1 Validate endpoint attachments | T12 | `core/actuator.py`, `pipeline.py` (pre-flight) | `core/test_actuator.py::test_same_body_rejected`; `core/test_actuator.py::test_body_name_typo_suggests`; `test_pipeline.py::test_preflight_candidate_body`; `osim/test_component.py::test_same_body_rejected` | - (whether a mount is physically sensible is `physical-review-checklist.md` item 3) |
| G4.2 Endpoint geometry | T12 | `core/actuator.py` | `core/test_actuator.py::test_endpoint_geometry_direct`; `core/test_actuator.py::test_planar_geometry_and_signed_transmission` | - |
| G4.3 Reject coincident endpoints | T12 | `core/actuator.py` | `core/test_actuator.py::test_coincident_endpoints_error_not_nan`; `core/test_actuator.py::test_endpoint_geometry_at_threshold_boundary` | - |
| G4.4 Both endpoint forces | T12 | `core/actuator.py` | `core/test_actuator.py::test_endpoint_forces_equal_opposite_and_effect_equals_R_f` | - |
| G4.5 Signed transmission | T12 | `core/actuator.py`, `core/multijoint.py` (matrix form) | `core/test_actuator.py::test_planar_geometry_and_signed_transmission`; `core/test_multijoint.py::test_transmission_matrix_rows_are_coordinates_columns_are_actuators` | - |
| G4.6 Cross-check transmission independently | T12 | `core/actuator.py` (dL/dq cross-check), `core/feasibility.py` (`cross_check_for_feasibility`), `osim/component.py` | `core/test_actuator.py::test_planar_moment_about_pip_matches`; `core/test_actuator.py::test_cross_check_fails_when_transmission_disagrees`; `core/test_actuator.py::test_cross_check_pass_message_states_the_difference_and_tolerance`; `core/test_feasibility.py::test_cross_check_for_feasibility_maps_fail_to_unassessed`; `test_pipeline.py::test_a_failed_cross_check_leaves_the_candidate_unassessed_not_infeasible`; `osim/test_component.py::test_installed_actuator_sign_and_scaling` | - |
| G4.7 Flag problematic leverage | T12, T17 | `core/actuator.py`, `core/sweep.py` | `core/test_actuator.py::test_zero_leverage_warning`; `core/test_actuator.py::test_non_target_torque_warning`; `core/test_sweep.py::test_direction_flip_reported`; `test_pipeline.py::test_zero_leverage_keeps_its_cause_end_to_end` | - |

## G5: single-joint force solver

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G5.1 Scalar force requirement | T13 | `core/solver1d.py` | `core/test_solver1d.py::test_planar_pull_required`; `core/test_solver1d.py::test_push_required` | - |
| G5.2 Zero demand and zero leverage | T13 | `core/solver1d.py` | `core/test_solver1d.py::test_zero_demand_vs_zero_leverage`; `core/test_solver1d.py::test_near_zero_leverage_boundary`; `core/test_solver1d.py::test_tiny_demand_with_zero_leverage_is_feasible_zero` | - |
| G5.3 Direction and force bounds | T13, T14 | `core/solver1d.py`, `core/feasibility.py` | `core/test_solver1d.py::test_push_only_cannot_pull_and_is_not_clamped`; `core/test_solver1d.py::test_pull_only_cannot_push_and_is_not_clamped`; `core/test_feasibility.py::test_direction_not_allowed_fails_with_unclamped_value`; `test_pipeline.py::test_force_over_the_rating_is_infeasible_and_not_clamped` | - |
| G5.4 Produced torque and residual | T13 | `core/solver1d.py` | `core/test_solver1d.py::test_residual_tolerance_boundary`; `core/test_solver1d.py::test_result_is_frozen_plain_floats` | - |
| G5.5 Support assumptions | T13 | `core/solver1d.py`, `core/case.py` (`scope.supports`) | `core/test_solver1d.py::test_support_assumption_recorded` | partly human: whether ideal supports are acceptable on a real hand: `physical-review-checklist.md` item 4 |

## G6: OpenSim force-component integration

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G6.1 Inspect the installed actuator API | T16 | `osim/component.py`, `docs/opensim-actuator-notes.md` | `osim/test_component.py::test_installed_actuator_sign_and_scaling`; `osim/test_component.py::test_push_sign_is_a_unit_sign` | - |
| G6.2 Add the actuator to a run-local model | T16 | `osim/component.py` (`build_actuated_model`) | `osim/test_component.py::test_source_model_unchanged_and_no_duplicate`; `osim/test_component.py::test_disabled_forces_and_single_actuator`; `osim/test_component.py::test_ground_endpoint_unsupported` | - |
| G6.3 Control-to-force scaling | T16, T14 | `osim/component.py`, `core/feasibility.py` | `osim/test_component.py::test_installed_actuator_sign_and_scaling`; `osim/test_component.py::test_record_values_expose_applied_force`; `core/test_feasibility.py::test_force_limit_inclusive_boundary_is_pass` | - (`optimal_force` is a scale, not a rating; limits live in `core/feasibility.py`) |
| G6.4 Cross-check component force effects | T16 | `osim/component.py`, `core/actuator.py` | `osim/test_component.py::test_push_sign_is_plus_one_on_pip_dorsal`; `osim/test_component.py::test_negative_control_reverses`; `osim/test_component.py::test_installed_actuator_sign_and_scaling` | - |
| G6.5 Component lifecycle | T16 | `osim/component.py` | `osim/test_component.py::test_save_reload_reproduces_mapping`; `osim/test_component.py::test_source_model_unchanged_and_no_duplicate`; `osim/test_component.py::test_model_without_actuator_is_rejected` | - |
| G6.6 Clearly scoped preview | T16 | `osim/component.py` (`export_preview`) | `osim/test_component.py::test_preview_export_documents_omissions`; `osim/test_component.py::test_preview_requires_provenance`; `osim/test_component.py::test_preview_refuses_to_overwrite` | - |

## G7: constraints and feasibility

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G7.1 Known hardware limits | T14, T17 | `core/feasibility.py`, `core/case.py` (`hardware`) | `core/test_feasibility.py::test_force_limit_populates_every_field_on_push`; `core/test_feasibility.py::test_length_range_fields_and_inclusive_bounds`; `core/test_feasibility.py::test_stroke_value_is_max_minus_min_and_passes_inclusive`; `core/test_feasibility.py::test_speed_over_the_rating_fails_at_the_measured_rate` | partly human: no real actuator is selected. Every rating in the repo is the synthetic `synthetic-actuator-v0`; real ratings need a human |
| G7.2 Residual-torque tolerance | T14 | `core/feasibility.py`, `core/case.py` (`tolerances`) | `core/test_feasibility.py::test_residual_pass_inclusive_and_fail`; `core/test_feasibility.py::test_one_failing_residual_blocks_feasibility` | - (1e-6 N·m approved as final by the project owner on 2026-11-26) |
| G7.3 Unknown limits stay unassessed | T14 | `core/feasibility.py` | `core/test_feasibility.py::test_unknown_limit_is_unassessed_never_pass`; `core/test_feasibility.py::test_overall_unknown_never_becomes_feasible_end_to_end`; `core/test_feasibility.py::test_force_limit_no_hardware_is_unassessed_limit_unknown`; `test_pipeline.py::test_no_hardware_leaves_hardware_limits_unassessed_missing_field` | - |
| G7.4 Meaningful failure codes | T14 | `core/states.py` (`Reason`), `core/feasibility.py` | `core/test_states_units.py::test_reason_members_exact_and_lowercase_values`; `core/test_feasibility.py::test_direction_zero_leverage_fails_and_keeps_its_cause` | - |
| G7.5 Track unmodelled physical checks | T14 | `core/feasibility.py` (`UNMODELLED`, `unmodelled_checks`), `report.py` | `core/test_feasibility.py::test_unmodelled_checks_all_unassessed_not_modelled`; `core/test_feasibility.py::test_unmodelled_listed_but_do_not_block_modelled_feasibility`; `core/test_feasibility.py::test_overall_ignores_unmodelled_names_even_if_they_fail`; `test_report.py::test_load_only_report_lists_unmodelled_checks` | partly human: evaluating the six checks (collision, clearance, buckling, bracket and strap loads, skin pressure, comfort) is `physical-review-checklist.md` item 5 |

## G8: pose sweeps and candidate comparison

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G8.1 Posture sampling | T17 | `core/sweep.py`, `core/case.py` (`pose_range`) | `core/test_sweep.py::test_grid_expansion_ids_and_inclusive_stop`; `core/test_sweep.py::test_coordinated_times`; `core/test_sweep.py::test_report_records_evaluated_poses_interpretation_and_force_frame` | - |
| G8.2 Candidate-by-pose loop | T17 | `pipeline.py`, `core/sweep.py` | `test_pipeline.py::test_each_pose_gets_each_candidate`; `test_pipeline.py::test_pipeline_partial_failure_keeps_other_poses`; `core/test_sweep.py::test_failed_pose_retained_not_zero` | - |
| G8.3 Aggregate force and travel | T17 | `core/sweep.py` | `core/test_sweep.py::test_aggregates_reconcile_with_records`; `core/test_sweep.py::test_no_push_or_no_pull_is_none_not_zero`; `core/test_sweep.py::test_worst_residual_is_the_largest_magnitude_signed` | - |
| G8.4 Plot-ready series | T17 | `core/sweep.py`, `report.py` (`series.csv`) | `core/test_sweep.py::test_series_rows_columns_and_values`; `core/test_sweep.py::test_series_has_one_requested_coordinate_column_per_varied_coordinate`; `test_cli.py::test_an_analytic_sweep_writes_series_csv` | - |
| G8.5 Pose-sampling sensitivity | T18, T20 | `sensitivity.py` (`sampling_sensitivity`), `core/compare.py` (`compare_runs`, `refine_pose_range`), `sensitivity.py::run_report`, `scripts/sensitivity_report.py`, `docs/reports/sensitivity-2026-11-26.md` | `test_sensitivity.py::test_sensitivity_detects_missed_peak`; `core/test_compare.py::test_a_crossing_pair_the_coarse_step_misses_is_new`; `core/test_compare.py::test_refine_halves_step`; `test_sensitivity_report.py::test_sensitivity_report_analytic_sections` | - (a finer grid is still a sample; no continuous-motion guarantee is claimed) |
| G8.6 Filter feasibility before ranking | T17 | `core/compare.py` (`compare_candidates`) | `core/test_compare.py::test_unassessed_never_ranked_as_winner`; `core/test_compare.py::test_ranked_by_peak_ascending_and_peak_is_the_larger_of_push_and_pull`; `test_comparison_pipeline.py::test_a_timed_path_over_the_speed_rating_is_infeasible_and_never_ranked` | - |
| G8.7 Stage candidate generation | T17 (manual candidates only) | `core/compare.py` | `core/test_compare.py::test_rationale_names_objective_eligibility_unresolved_checks_and_the_source`; `test_comparison_pipeline.py::test_cli_prints_an_honest_comparison_line` | - (automatic candidate search is not built; the result is labelled "best among tested candidates") |
| G8.8 Speed only with time information | T17 | `core/sweep.py`, `core/feasibility.py` (`check_speed`), `core/units.py` | `core/test_sweep.py::test_untimed_has_no_speed`; `core/test_sweep.py::test_speed_skips_non_positive_time_steps_and_never_divides_by_zero`; `core/test_sweep.py::test_untimed_speed_check_is_not_applicable_and_changes_no_result`; `core/test_case.py::test_hardware_speed_nine_mm_per_s_is_exactly_0_009` | - (no dynamics or power) |

## G9: multi-joint and multi-actuator solver

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G9.1 Transmission matrix | T19 | `core/multijoint.py` | `core/test_multijoint.py::test_transmission_matrix_rows_are_coordinates_columns_are_actuators`; `core/test_multijoint.py::test_transmission_matrix_never_mixes_coordinate_orders` | - |
| G9.2 Bounded coupled problem | T19 | `core/multijoint.py` | `core/test_multijoint.py::test_diagonal_exact_unique`; `core/test_multijoint.py::test_bounds_respected_push_only_needing_pull`; `core/test_multijoint.py::test_force_bounds_by_direction` | - |
| G9.3 Rank and non-uniqueness | T19 | `core/multijoint.py` | `core/test_multijoint.py::test_over_actuated_non_unique_uses_l1`; `core/test_multijoint.py::test_rank_deficient_parallel_columns`; `core/test_multijoint.py::test_a_row_with_no_leverage_is_rank_deficient_zero_leverage_and_still_solved` | - |
| G9.4 Expose residuals | T19 | `core/multijoint.py`, `pipeline.py` | `core/test_multijoint.py::test_one_actuator_two_joints_is_approximate_with_residuals`; `core/test_multijoint.py::test_approximate_is_always_infeasible_after_evaluation`; `test_coupled_pipeline.py::test_cli_coupled_line_for_an_approximate_pose_says_infeasible_with_residuals` | - |
| G9.5 Source of remaining torque | T19 | `core/multijoint.py`, `core/case.py` (`human_contribution_Nm`) | `core/test_multijoint.py::test_never_max_of_per_joint`; `core/test_multijoint.py::test_support_torque_and_unassigned_demand_reported`; `test_coupled_pipeline.py::test_unresolved_human_contribution_is_unassessed_with_its_own_reason` | partly human: a real human, passive or constraint contribution is an input a person must supply; the repo uses 0 |
| G9.6 Constrained-coordinate handling | T19 | `core/multijoint.py`, `pipeline.py`, `osim/backend.py` | `core/test_multijoint.py::test_transmission_matrix_unknown_coordinate_is_refused`; `test_coupled_pipeline.py::test_coupled_matrix_rows_follow_the_target_order_not_the_backend_order`; `test_coupled_pipeline.py::test_pipeline_coupled_real_model_three_dorsal_seeds`; `osim/test_backend.py::test_dependent_coordinate_as_target_rejected` | - |

## G10: execution orchestration and results

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G10.1 One execution entry point | T10, T11 | `pipeline.py` (`run_pipeline`), `cli.py`, README "Quick start" and `docs/user-guide.md` "Commands" | `test_pipeline.py::test_analytic_end_to_end_values`; `test_cli.py::test_cli_first_case_load_only` | - |
| G10.2 CLI and file execution first | T11 | `cli.py`, `pyproject.toml` (`griplab` script) | `test_cli.py::test_cli_run_analytic_writes_complete_bundle`; `test_cli.py::test_python_m_griplab_cli_runs`; `test_cli.py::test_cli_invalid_case_exit_2` | - |
| G10.3 Run provenance | T10, T11 | `report.py`, `osim/environment.py` | `test_report.py::test_snapshot_and_hash`; `test_report.py::test_input_hash_is_the_documented_formula`; `osim/test_environment.py::test_identity_has_all_keys_and_known_values`; `test_cli.py::test_report_records_run_id_and_utc_timestamps` | - |
| G10.4 Lifecycle and partial results | T10, T11 | `results.py`, `cli.py`, `pipeline.py` | `test_cli.py::test_cli_partial_run_exit_5`; `test_cli.py::test_cli_all_poses_failed_exit_1`; `test_pipeline.py::test_every_pose_failing_is_failed_not_partial_completed`; `test_pipeline.py::test_keyboard_interrupt_is_failed_and_cancelled`; `test_no_feasible_head.py::test_partial_wins_over_no_feasible`; `test_comparison_pipeline.py::test_a_post_processing_failure_exits_7` | - |
| G10.5 Robust result bundles | T10 | `report.py` (`write_bundle`) | `test_report.py::test_complete_manifest_only_for_completed`; `test_report.py::test_nan_never_serialised`; `test_report.py::test_null_and_zero_distinct_in_csv`; `test_report.py::test_failure_leaves_no_tmp_dir` | - |
| G10.6 Separate old and current results | T10, T11 | `report.py`, `cli.py`, `reference.py` | `test_report.py::test_existing_run_dir_untouched`; `test_cli.py::test_reference_source_is_labelled_not_computed`; `test_cli.py::test_run_without_a_load_does_not_say_computed`; `test_cli.py::test_computed_run_with_a_synthetic_mount_never_says_computed` | - |
| G10.7 Path and execution boundaries | T10, T11 | `docs/deployment-scope.md`, `report.py`, `cli.py` | `test_report.py::test_unsafe_run_id_rejected`; `core/test_case.py::test_rejects_output_directory_key`; `test_cli.py::test_run_refuses_an_out_dir_under_reference_before_writing`; `test_cli.py::test_guard_refuses_extended_length_and_unc_forms`; `test_cli.py::test_run_refuses_an_unwritable_out_before_running`; `test_cli.py::test_cli_output_exists_exit_2` | - (local single-user scope only; web-style risks are deferred and recorded in `docs/deployment-scope.md`) |

## G11: verification and reproducibility

| Item | Task | Files | Tests | Human |
|---|---|---|---|---|
| G11.1 Numerical unit tests | every task, T9, T20 | `tests/core/`, `tests/fixtures/planar.py`, `docs/reproducibility-notes.md` | `core/test_states_units.py::test_deg_to_rad_and_mm_to_m`; `core/test_kinematics.py::test_holding_torques_is_minus_J_times_F`; `core/test_actuator.py::test_endpoint_forces_equal_opposite_and_effect_equals_R_f`; `core/test_kinematics.py::test_jacobian_columns_rotating_point`; `core/test_solver1d.py::test_residual_tolerance_boundary`; `core/test_multijoint.py::test_one_actuator_two_joints_is_approximate_with_residuals`; `core/test_case.py::test_human_contribution_null_stays_none_and_zero_stays_zero`; `test_report.py::test_null_and_zero_distinct_in_csv`. Command: `python -m pytest -v` | - |
| G11.2 Simple analytic mechanism | T4, T12, T13 | `core/analytic.py`, `tests/fixtures/analytic_case.json` | `core/test_actuator.py::test_planar_geometry_and_signed_transmission`; `core/test_actuator.py::test_planar_moment_about_pip_matches`; `core/test_solver1d.py::test_planar_pull_required`; `test_pipeline.py::test_analytic_end_to_end_values` | - |
| G11.3 Real OpenSim integration tests | every task, T9, T20 | `tests/osim/`, `tests/conftest.py`, `tests/test_opensim_gate.py` | `osim/test_first_case_reproduction.py::test_first_case_reproduced_on_local_model`; `osim/test_component.py::test_save_reload_reproduces_mapping`; `osim/test_backend.py::test_jacobian_at_pip_90_real_model`; `test_opensim_gate.py::test_require_opensim_turns_skips_into_failures`. Evidence that OpenSim ran: `python -m pytest -v --require-opensim` with 0 skipped | partly human: the passed count on the locked env is recorded in the README "Last verified"; a second machine is `reproduce.md` |
| G11.4 Adversarial inputs | every task, T8 (assembly mismatch) | `tests/osim/test_backend.py`, `tests/core/test_kinematics.py`, `tests/core/test_actuator.py`, `tests/core/test_solver1d.py`, `tests/core/test_feasibility.py`, `tests/core/test_case.py`; assembly mismatch (`Reason.ASSEMBLY_MISMATCH`) also in `tests/test_pipeline.py` and `tests/core/test_actuator.py` | `osim/test_backend.py::test_unknown_body_real_model`; `core/test_actuator.py::test_coincident_endpoints_error_not_nan`; `core/test_solver1d.py::test_zero_demand_vs_zero_leverage`; `core/test_solver1d.py::test_pull_only_cannot_push_and_is_not_clamped`; `core/test_feasibility.py::test_force_limit_no_hardware_is_unassessed_limit_unknown`; `core/test_case.py::test_min_length_above_max_rejected`; `osim/test_backend.py::test_assembly_mismatch_on_constrained_copy`; `core/test_kinematics.py::test_verify_readback_raises_on_mismatch`; `osim/test_backend.py::test_raw_assembly_exception_is_classified` | - |
| G11.5 Numerical and input sensitivity | T18, T20 | `sensitivity.py`, `sensitivity.py::run_report`, `scripts/sensitivity_report.py`, `docs/reports/sensitivity-2026-11-26.md` | `test_sensitivity.py::test_sensitivity_detects_missed_peak`; `core/test_compare.py::test_compare_runs_reports_peak_stroke_and_new_flip_poses`; `test_sensitivity_report.py::test_sensitivity_report_analytic_sections` | - (thresholds approved as final on 2026-11-26; re-read the report when real mounts and hardware arrive) |
| G11.6 Reproduce on a teammate's computer | T20 | `docs/reproduce.md`, `env/griplab-win-64.lock.txt` | - (document only; nothing automated runs on a second machine) | **human**: execution on a second machine and recording the result or the discrepancy |
| G11.7 Review contact and attachments physically | T20 | `docs/physical-review-checklist.md` | - (document only; `reference/first-case/verification.md` records contact and moment-balance review as pending) | **human**: the whole review |
| G11.8 Controlled bench check | T20 | `docs/bench-protocol.md` | - (document only; not approval for powered wearer testing) | **human**: agreeing the fixture and tolerance, running the bench, and judging the result |
