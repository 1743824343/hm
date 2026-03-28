function [phase_state, phase_index, phase_name] = function_update_berthing_phase(time, eta, nu, phase_state, PARAMETERS)
    berth_pose = PARAMETERS.BERTHING.BERTH_POSE;
    heading_error = function_wrap_to_pi(eta(3) - berth_pose(3));
    body_error = function_calculate_rotation_matrix(berth_pose(3))' * [eta(1:2) - berth_pose(1:2); heading_error];
    distance_to_berth = norm(eta(1:2) - berth_pose(1:2));
    speed_norm = norm(nu(1:2));
    elapsed = time - phase_state.phase_start_time;
    phase_limits = PARAMETERS.BERTHING.PHASE_DURATIONS(:);
    switch_cfg = PARAMETERS.BERTHING.PHASE_SWITCH;

    switch phase_state.current_phase
        case 1
            should_advance = distance_to_berth <= switch_cfg.APPROACH_DISTANCE || elapsed >= phase_limits(1);
        case 2
            should_advance = abs(body_error(2)) <= switch_cfg.ALIGNMENT_LATERAL_ERROR && abs(heading_error) <= switch_cfg.ALIGNMENT_HEADING_ERROR;
            should_advance = should_advance || elapsed >= phase_limits(2);
        case 3
            should_advance = distance_to_berth <= switch_cfg.DECEL_DISTANCE && speed_norm <= switch_cfg.DECEL_SPEED;
            should_advance = should_advance || elapsed >= phase_limits(3);
        otherwise
            should_advance = false;
    end

    if should_advance && phase_state.current_phase < 4
        phase_state.current_phase = phase_state.current_phase + 1;
        phase_names = ["approach", "alignment", "deceleration", "terminal_holding"];
        phase_state.current_phase_name = phase_names(phase_state.current_phase);
        phase_state.phase_start_time = time;
        phase_state.phase_start_pose = eta;
        phase_state.phase_entry_count = phase_state.phase_entry_count + 1;
        phase_state.phase_transition_log(phase_state.phase_entry_count).time = time;
        phase_state.phase_transition_log(phase_state.phase_entry_count).phase_index = phase_state.current_phase;
        phase_state.phase_transition_log(phase_state.phase_entry_count).phase_name = phase_state.current_phase_name;
    end

    phase_index = phase_state.current_phase;
    phase_name = phase_state.current_phase_name;
end
