function [reference, dot_reference, ddot_reference] = function_generate_berthing_reference_from_phase(time, phase_state, PARAMETERS)
    phase_index = phase_state.current_phase;
    phase_start_pose = phase_state.phase_start_pose;
    phase_target = phase_state.phase_targets{phase_index};
    phase_elapsed = time - phase_state.phase_start_time;
    phase_durations = PARAMETERS.BERTHING.PHASE_DURATIONS(:);

    if phase_index < 4
        duration = phase_durations(phase_index);
        [reference, dot_reference, ddot_reference] = function_smooth_phase_reference(phase_elapsed, duration, phase_start_pose, phase_target);
    else
        reference = phase_target;
        dot_reference = zeros(3, 1);
        ddot_reference = zeros(3, 1);
    end
end
