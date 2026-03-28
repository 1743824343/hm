# Architecture Note

## Original Tracking Repository

- Vessel dynamics model:
  The original simulator propagates the planar surface-vessel state with inertia `M`, centripetal matrix `C(u,v,r)`, damping `D(u,v,r)`, and rotation matrix `R(psi)`. The update chain is assembled in `function_calculate_ship_motion.m`.
- State variables:
  The original state vector is `[x; y; yaw; dot_x; dot_y; dot_yaw; u; v; r]`, where `X1 = [x; y; yaw]`, `X2 = [dot_x; dot_y; dot_yaw]`, and `U = [u; v; r]`.
- Reference trajectory generation:
  `function_calculate_reference.m` returns analytic reference position, velocity, and acceleration in inertial coordinates.
- Controller entry points:
  `run_simulation.m` calls `function_control_asnsta.m`, `function_control_shen_bing.m`, `function_control_mien_van.m`, and `function_control_mien_van_thach.m` once per step.
- Disturbance modeling:
  `function_calculate_disturbance.m` injects nonlinear exogenous disturbance terms and `function_calculate_model_uncertain.m` injects structured model mismatch.
- Simulation loop:
  `run_simulation.m` computes the reference, evaluates each controller, advances the plant, and stores histories for all methods.
- Output / plotting scripts:
  `plot_simulation.m` generates trajectory, control, and tracking-error figures for the original paper-style comparison.

## Berthing Extension

- The original example is preserved under `mode = "tracking"` in `simulation.m`.
- The new berthing workflow is enabled with `mode = "autonomous_berthing"` and dispatched by `run_berthing_experiments.m`.
- `berthing_config.m` centralizes all berthing parameters, including prescribed-performance bounds, disturbance settings, fault schedules, event-trigger thresholds, and output paths.
- `run_berthing_simulation.m` is the new simulation loop for comparison modes.
- `function_apply_berthing_scenario.m` maps scenario-set definitions into disturbance/fault activations, which keeps the experiment layer extensible for future cooperative docking or planner-generated scenarios.
- `function_generate_berthing_reference.m` and `function_smooth_phase_reference.m` generate the four berthing phases: approach, alignment, deceleration, and terminal holding.
- `function_prescribed_performance.m` computes time-varying error funnels for `x`, `y`, and `yaw`.
- `function_control_berthing_ppc.m` provides the prescribed-performance comparison controller.
- `function_control_berthing_hosmc.m` provides the smooth higher-order sliding mode controller using a super-twisting-style internal state.
- `function_get_thruster_faults.m`, `function_apply_thruster_faults.m`, and `function_allocate_event_triggered_thrust.m` handle configurable fault injection and event-triggered thrust updates.
- `function_calculate_berthing_disturbance.m` adds constant-current, slowly varying, and wave-like disturbance terms.
- `function_compute_berthing_metrics.m`, `function_aggregate_berthing_results.m`, `plot_berthing_results.m`, `function_save_berthing_summary.m`, and `function_generate_berthing_summary_markdown.m` provide a publication-oriented evaluation/reporting layer.

## Assumptions

- The berthing framework keeps the original 3-DOF generalized-force vessel model and uses an identity allocation matrix as a simplified thrust allocator. This keeps the first milestone reproducible and modular.
- The fault-tolerant modes use fault-aware compensation based on the configured fault schedule. This is a benchmark assumption for controlled simulation studies, not an online diagnosis algorithm.
- Future integration points are centralized in `PARAMETERS.EXTENSIONS`, so cooperative docking logic, higher-level planners, or learned trajectory prediction modules can be added without rewriting the low-level berthing experiment loop.
