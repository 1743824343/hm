function fault_state = function_get_thruster_faults(time, PARAMETERS)
    fault_state = struct( ...
        'active_schedule_index', 0, ...
        'effectiveness', ones(3, 1), ...
        'bias', zeros(3, 1), ...
        'stuck_mask', false(3, 1), ...
        'stuck_value', zeros(3, 1));

    if ~PARAMETERS.FAULTS.ENABLED
        return;
    end

    schedule = PARAMETERS.FAULTS.SCHEDULE;
    for i = 1:numel(schedule)
        if time >= schedule(i).start_time && time < schedule(i).end_time
            fault_state.active_schedule_index = i;
            fault_state.effectiveness = schedule(i).effectiveness;
            fault_state.bias = schedule(i).bias;
            fault_state.stuck_mask = schedule(i).stuck_mask;
            fault_state.stuck_value = schedule(i).stuck_value;
        end
    end
end
