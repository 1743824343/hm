function function_generate_berthing_summary_markdown(RESULTS, PARAMETERS)
    aggregate = function_aggregate_berthing_results(RESULTS);
    output_file = fullfile(PARAMETERS.OUTPUTS.RUN_DIRECTORY, 'summary.md');
    file_id = fopen(output_file, 'w');

    fprintf(file_id, '# Autonomous USV Berthing Summary\n\n');
    fprintf(file_id, '## Problem Definition\n\n');
    fprintf(file_id, '- Autonomous berthing target pose: `(x, y, yaw) = (%.2f, %.2f, %.2f rad)`.\n', PARAMETERS.BERTHING.BERTH_POSE(1), PARAMETERS.BERTHING.BERTH_POSE(2), PARAMETERS.BERTHING.BERTH_POSE(3));
    fprintf(file_id, '- Terminal velocity threshold: `||v_T|| < %.3f`.\n', PARAMETERS.BERTHING.SUCCESS_SPEED_TOLERANCE);
    fprintf(file_id, '- Hold-time requirement: `T_hold = %.2f s` inside the berth region.\n', PARAMETERS.BERTHING.HOLD_TIME_REQUIREMENT);
    fprintf(file_id, '- Strict success criterion: final position error < %.3f m, final heading error < %.3f deg, terminal velocity norm < %.3f, and sustained berth occupancy over the full hold window.\n\n', PARAMETERS.BERTHING.SUCCESS_POSITION_TOLERANCE, rad2deg(PARAMETERS.BERTHING.SUCCESS_HEADING_TOLERANCE), PARAMETERS.BERTHING.SUCCESS_SPEED_TOLERANCE);

    fprintf(file_id, '## Methods Compared\n\n');
    fprintf(file_id, '- `Baseline-SMC`\n');
    fprintf(file_id, '- `PP-SMC`\n');
    fprintf(file_id, '- `FT-HOSMC`\n');
    fprintf(file_id, '- `PP-FT-HOSMC-ETTA`\n\n');

    fprintf(file_id, '## Scenarios\n\n');
    for i = 1:numel(PARAMETERS.SCENARIOS)
        scenario = PARAMETERS.SCENARIOS(i);
        fprintf(file_id, '- **%s**: disturbances=%d, faults=%d, current scale=%.2f, slow disturbance scale=%.2f, wave scale=%.2f.\n', ...
            scenario.display_name, scenario.enable_disturbance, scenario.enable_faults, scenario.current_scale, scenario.slowly_varying_scale, scenario.wave_scale);
    end
    fprintf(file_id, '\n');

    fprintf(file_id, '## Metrics\n\n');
    fprintf(file_id, '- success\n');
    fprintf(file_id, '- final_position_error\n');
    fprintf(file_id, '- final_heading_error\n');
    fprintf(file_id, '- terminal_velocity_norm\n');
    fprintf(file_id, '- settling_time\n');
    fprintf(file_id, '- minimum_distance_to_berth\n');
    fprintf(file_id, '- control_effort\n');
    fprintf(file_id, '- total_thrust_variation\n');
    fprintf(file_id, '- trigger_count\n');
    fprintf(file_id, '- mean_inter_event_time\n');
    fprintf(file_id, '- wear_proxy\n\n');

    fprintf(file_id, '## Key Findings\n\n');
    for i = 1:numel(aggregate.methods)
        fprintf(file_id, '- **%s**: success rate %.2f, mean final position error %.3f m, mean heading error %.3f deg, mean settling time %.3f s, mean control effort %.3f, mean trigger count %.2f, mean inter-event time %.3f s, mean wear proxy %.3f.\n', ...
            char(aggregate.methods(i)), ...
            aggregate.success_rate(i), ...
            aggregate.final_position_error_mean(i), ...
            aggregate.final_heading_error_mean(i), ...
            aggregate.settling_time_mean(i), ...
            aggregate.control_effort_mean(i), ...
            aggregate.trigger_count_mean(i), ...
            aggregate.mean_inter_event_time_mean(i), ...
            aggregate.wear_proxy_mean(i));
    end

    fprintf(file_id, '\n## Output Artifacts\n\n');
    fprintf(file_id, '- `performance_summary.csv`: per-scenario, per-method quantitative metrics.\n');
    fprintf(file_id, '- `method_summary.csv`: aggregated method-level averages and success rates.\n');
    fprintf(file_id, '- Scenario folders: publication-grade trajectory, phase portrait, envelope, heading, thrust, and trigger figures.\n');
    fprintf(file_id, '- `method_comparison_bars.png`: bar-chart comparison across methods.\n');

    fclose(file_id);
end
