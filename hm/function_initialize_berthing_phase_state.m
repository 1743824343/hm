function phase_state = function_initialize_berthing_phase_state(PARAMETERS)
    berth_pose = PARAMETERS.BERTHING.BERTH_POSE;
    berth_heading = berth_pose(3);
    forward_direction = [cos(berth_heading); sin(berth_heading)];
    lateral_direction = [-sin(berth_heading); cos(berth_heading)];

    approach_point = berth_pose(1:2) - PARAMETERS.BERTHING.APPROACH_DISTANCE * forward_direction + PARAMETERS.BERTHING.ALIGNMENT_OFFSET * lateral_direction;
    alignment_point = berth_pose(1:2) - PARAMETERS.BERTHING.DECEL_DISTANCE * forward_direction;
    start_pose = PARAMETERS.SIMULATION.INITIAL_ETA;
    approach_heading = atan2(approach_point(2) - start_pose(2), approach_point(1) - start_pose(1));

    phase_state = struct();
    phase_state.current_phase = 1;
    phase_state.current_phase_name = "approach";
    phase_state.phase_start_time = 0.0;
    phase_state.phase_start_pose = start_pose;
    phase_state.phase_entry_count = 1;
    phase_state.phase_transition_log = struct('time', 0.0, 'phase_index', 1, 'phase_name', "approach");
    phase_state.phase_targets = { ...
        [approach_point; approach_heading], ...
        [alignment_point; berth_heading], ...
        berth_pose, ...
        berth_pose};
end
