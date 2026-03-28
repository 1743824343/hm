function [tau_command, event_triggered, allocator_state] = function_allocate_event_triggered_thrust(requested_tau, time, allocator_state, PARAMETERS, event_trigger_enabled)
    delta_tau = requested_tau - allocator_state.last_command;
    inter_event_time = NaN;

    if ~event_trigger_enabled
        tau_command = requested_tau;
        event_triggered = false;
        allocator_state.last_command = tau_command;
        allocator_state.last_update_time = time;
        allocator_state.total_variation = allocator_state.total_variation + sum(abs(delta_tau));
        allocator_state.wear_proxy = allocator_state.wear_proxy + sum(abs(delta_tau) .^ 1.2);
        return;
    end

    elapsed = time - allocator_state.last_update_time;
    relative_error = norm(delta_tau, 2) / max(1.0, norm(allocator_state.last_command, 2));
    absolute_trigger = any(abs(delta_tau) >= PARAMETERS.EVENT_TRIGGER.ABSOLUTE_THRESHOLD);
    relative_trigger = relative_error >= PARAMETERS.EVENT_TRIGGER.RELATIVE_THRESHOLD;
    max_interval_trigger = elapsed >= PARAMETERS.EVENT_TRIGGER.MAX_INTER_EVENT;
    min_interval_satisfied = elapsed >= PARAMETERS.EVENT_TRIGGER.MIN_INTER_EVENT;

    event_triggered = min_interval_satisfied && (absolute_trigger || relative_trigger || max_interval_trigger);
    yaw_force_update = abs(requested_tau(3) - allocator_state.last_command(3)) >= 3.0;
    if yaw_force_update
        event_triggered = true;
    end
    if allocator_state.last_update_time < 0
        event_triggered = true;
    end

    if event_triggered
        tau_command = requested_tau;
        if allocator_state.last_update_time >= 0
            inter_event_time = time - allocator_state.last_update_time;
        end
        allocator_state.last_command = tau_command;
        allocator_state.last_update_time = time;
        allocator_state.update_count = allocator_state.update_count + 1;
        allocator_state.total_variation = allocator_state.total_variation + sum(abs(delta_tau));
        allocator_state.wear_proxy = allocator_state.wear_proxy + sum(abs(delta_tau) .^ 1.2);
        allocator_state.update_times(end + 1) = time;
        allocator_state.inter_event_times(end + 1) = inter_event_time;
    else
        tau_command = allocator_state.last_command;
    end
end
