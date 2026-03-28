function [reference, dot_reference, ddot_reference, phase_index, phase_name] = function_generate_berthing_reference(time, PARAMETERS)
    phase_durations = PARAMETERS.BERTHING.PHASE_DURATIONS(:);
    transition_times = [0; cumsum(phase_durations)];
    berth_pose = PARAMETERS.BERTHING.BERTH_POSE;
    berth_heading = berth_pose(3);

    forward_direction = [cos(berth_heading); sin(berth_heading)];
    lateral_direction = [-sin(berth_heading); cos(berth_heading)];
    approach_point = berth_pose(1:2) - PARAMETERS.BERTHING.APPROACH_DISTANCE * forward_direction + PARAMETERS.BERTHING.ALIGNMENT_OFFSET * lateral_direction;
    alignment_point = berth_pose(1:2) - PARAMETERS.BERTHING.DECEL_DISTANCE * forward_direction;

    start_pose = PARAMETERS.SIMULATION.INITIAL_ETA;
    approach_heading = atan2(approach_point(2) - start_pose(2), approach_point(1) - start_pose(1));

    phase_start_pose = [ ...
        start_pose, ...
        [approach_point; approach_heading], ...
        [alignment_point; berth_heading], ...
        berth_pose];
    phase_end_pose = [ ...
        [approach_point; approach_heading], ...
        [alignment_point; berth_heading], ...
        berth_pose, ...
        berth_pose];

    if time >= transition_times(end)
        phase_index = 4;
        reference = berth_pose;
        dot_reference = zeros(3, 1);
        ddot_reference = zeros(3, 1);
        phase_name = "terminal_holding";
        return;
    end

    phase_index = find(time < transition_times(2:end), 1, 'first');
    local_time = time - transition_times(phase_index);
    duration = phase_durations(phase_index);

    [reference, dot_reference, ddot_reference] = function_smooth_phase_reference( ...
        local_time, duration, phase_start_pose(:, phase_index), phase_end_pose(:, phase_index));

    phase_names = ["approach", "alignment", "deceleration", "terminal_holding"];
    phase_name = phase_names(phase_index);
end
