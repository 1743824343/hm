function metrics = function_compute_berthing_metrics(RESULT, PARAMETERS)
    dt = PARAMETERS.SIMULATION.SAMPLING_TIME;
    position_error = vecnorm(RESULT.ETA(1:2, :) - RESULT.REFERENCE(1:2, :), 2, 1);
    heading_error = RESULT.REFERENCE(3, :) - RESULT.ETA(3, :);
    heading_error = arrayfun(@function_wrap_to_pi, heading_error);
    speed_norm = vecnorm(RESULT.NU(1:2, :), 2, 1);
    command_diff = [zeros(3, 1), diff(RESULT.TAU_COMMAND, 1, 2)];
    applied_diff = [zeros(3, 1), diff(RESULT.TAU_APPLIED, 1, 2)];

    final_error = RESULT.ETA(:, end) - PARAMETERS.BERTHING.BERTH_POSE;
    final_error(3) = function_wrap_to_pi(final_error(3));
    hold_samples = max(1, round(PARAMETERS.BERTHING.HOLD_TIME_REQUIREMENT / dt));
    final_hold_window = max(1, numel(RESULT.HOLD_REGION_OCCUPANCY) - hold_samples + 1):numel(RESULT.HOLD_REGION_OCCUPANCY);
    hold_success = all(RESULT.HOLD_REGION_OCCUPANCY(final_hold_window) > 0.5);

    success = ...
        norm(final_error(1:2)) <= PARAMETERS.BERTHING.SUCCESS_POSITION_TOLERANCE && ...
        abs(final_error(3)) <= PARAMETERS.BERTHING.SUCCESS_HEADING_TOLERANCE && ...
        speed_norm(end) <= PARAMETERS.BERTHING.SUCCESS_SPEED_TOLERANCE && ...
        hold_success;

    settling_mask = ...
        position_error <= PARAMETERS.BERTHING.SETTLING_POSITION_TOLERANCE & ...
        abs(heading_error) <= PARAMETERS.BERTHING.SETTLING_HEADING_TOLERANCE & ...
        speed_norm <= PARAMETERS.BERTHING.SETTLING_SPEED_TOLERANCE;
    settling_time = NaN;
    first_settled_index = find(settling_mask, 1, 'first');
    if ~isempty(first_settled_index)
        if all(settling_mask(first_settled_index:end))
            settling_time = RESULT.TIME(first_settled_index);
        end
    end

    metrics = struct();
    metrics.success = double(success);
    metrics.final_position_error = norm(final_error(1:2));
    metrics.final_heading_error_deg = rad2deg(abs(final_error(3)));
    metrics.final_relative_speed = speed_norm(end);
    metrics.terminal_velocity_norm = norm(RESULT.NU(:, end));
    metrics.min_distance_to_berth = min(RESULT.DISTANCE_TO_BERTH);
    metrics.settling_time = settling_time;
    metrics.control_effort = sum(vecnorm(RESULT.TAU_APPLIED, 2, 1)) * dt;
    metrics.total_variation = sum(sum(abs(command_diff), 1));
    metrics.trigger_count = sum(RESULT.EVENT_TRIGGER > 0.5);
    valid_inter_events = RESULT.INTER_EVENT_TIMES(isfinite(RESULT.INTER_EVENT_TIMES));
    if isempty(valid_inter_events)
        metrics.mean_inter_event_time = NaN;
        metrics.max_inter_event_time = NaN;
    else
        metrics.mean_inter_event_time = mean(valid_inter_events);
        metrics.max_inter_event_time = max(valid_inter_events);
    end
    metrics.wear_proxy = sum(sum(abs(applied_diff / dt) .^ 1.1, 1)) * dt;
    metrics.high_frequency_switching = sum(vecnorm(applied_diff, 1, 1) > 0.5);
    metrics.mean_command_norm = mean(vecnorm(RESULT.TAU_COMMAND, 2, 1));
    metrics.hold_success = double(hold_success);
    metrics.hold_time_requirement = PARAMETERS.BERTHING.HOLD_TIME_REQUIREMENT;
end
