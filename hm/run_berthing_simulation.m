function RESULT = run_berthing_simulation(PARAMETERS, mode_name, scenario_definition)
    time_vector = PARAMETERS.SIMULATION.TIME;
    total_steps = PARAMETERS.SIMULATION.TOTAL_STEPS;

    eta = PARAMETERS.SIMULATION.INITIAL_ETA;
    nu = PARAMETERS.SIMULATION.INITIAL_NU;

    baseline_state = zeros(25, 1);
    ppc_state = struct('nu_ref_previous', zeros(3, 1));
    hosmc_state = struct('super_twisting_state', zeros(3, 1), 'nu_ref_previous', zeros(3, 1));
    allocator_state = struct( ...
        'last_command', zeros(3, 1), ...
        'last_update_time', -inf, ...
        'update_count', 0, ...
        'total_variation', 0, ...
        'wear_proxy', 0, ...
        'update_times', [], ...
        'inter_event_times', []);
    phase_state = function_initialize_berthing_phase_state(PARAMETERS);
    previous_fault_index = -1;

    RESULT = struct();
    RESULT.MODE_NAME = mode_name;
    RESULT.SCENARIO_NAME = scenario_definition.name;
    RESULT.SCENARIO_DISPLAY_NAME = scenario_definition.display_name;
    RESULT.TIME = time_vector;
    RESULT.ETA = zeros(3, total_steps);
    RESULT.NU = zeros(3, total_steps);
    RESULT.REFERENCE = zeros(3, total_steps);
    RESULT.REFERENCE_DOT = zeros(3, total_steps);
    RESULT.REFERENCE_DDOT = zeros(3, total_steps);
    RESULT.ERROR = zeros(3, total_steps);
    RESULT.ERROR_BODY = zeros(3, total_steps);
    RESULT.RHO = zeros(3, total_steps);
    RESULT.TRANSFORMED_ERROR = zeros(3, total_steps);
    RESULT.TAU_DESIRED = zeros(3, total_steps);
    RESULT.TAU_COMMAND = zeros(3, total_steps);
    RESULT.TAU_APPLIED = zeros(3, total_steps);
    RESULT.DISTURBANCE = zeros(3, total_steps);
    RESULT.EVENT_TRIGGER = zeros(1, total_steps);
    RESULT.PHASE_INDEX = zeros(1, total_steps);
    RESULT.PHASE_NAME = strings(1, total_steps);
    RESULT.DISTANCE_TO_BERTH = zeros(1, total_steps);
    RESULT.RELATIVE_SPEED = zeros(1, total_steps);
    RESULT.SLIDING_SURFACE = zeros(3, total_steps);
    RESULT.THRUSTER_EFFECTIVENESS = zeros(3, total_steps);
    RESULT.THRUSTER_BIAS = zeros(3, total_steps);
    RESULT.FAULT_STUCK_MASK = zeros(3, total_steps);
    RESULT.HOLD_REGION_OCCUPANCY = zeros(1, total_steps);
    RESULT.TRIGGER_INTER_EVENT = NaN(1, total_steps);
    RESULT.TRIGGER_UPDATE_TIME = NaN(1, total_steps);
    RESULT.PHASE_TRANSITIONS = phase_state.phase_transition_log;
    RESULT.FAULT_LOG = struct('time', {}, 'schedule_index', {}, 'effectiveness', {}, 'bias', {}, 'stuck_mask', {}, 'stuck_value', {});

    for k = 1:total_steps
        time = time_vector(k);
        [phase_state, phase_index, phase_name] = function_update_berthing_phase(time, eta, nu, phase_state, PARAMETERS);
        [reference, dot_reference, ddot_reference] = function_generate_berthing_reference_from_phase(time, phase_state, PARAMETERS);
        error_inertial = eta - reference;
        error_inertial(3) = function_wrap_to_pi(error_inertial(3));

        switch mode_name
            case 'Baseline-SMC'
                dot_eta = function_calculate_rotation_matrix(eta(3)) * nu;
                baseline_state_vector = [eta; dot_eta; nu];
                [tau_desired, baseline_state] = function_control_asnsta( ...
                    time, reference, dot_reference, ddot_reference, baseline_state_vector, baseline_state, PARAMETERS, PARAMETERS.CONTROL.SETTLING_TIMES(1));
                ppc_snapshot = struct('rho', inf(3, 1), 'transformed_error', error_inertial);
                aux = struct('sliding_surface', zeros(3, 1));
                fault_compensation = false;
                event_trigger_enabled = false;

            case 'PP-SMC'
                [tau_desired, ppc_state, aux, ppc_snapshot] = function_control_berthing_ppc( ...
                    time, eta, nu, reference, dot_reference, ddot_reference, ppc_state, PARAMETERS);
                fault_compensation = false;
                event_trigger_enabled = false;

            case 'FT-HOSMC'
                PARAMETERS_FT = PARAMETERS;
                PARAMETERS_FT.PRESCRIBED_PERFORMANCE.ENABLED = false;
                [tau_desired, hosmc_state, aux, ppc_snapshot] = function_control_berthing_hosmc( ...
                    time, eta, nu, reference, dot_reference, ddot_reference, hosmc_state, PARAMETERS_FT);
                fault_compensation = true;
                event_trigger_enabled = false;

            case 'PP-FT-HOSMC-ETTA'
                [tau_desired, hosmc_state, aux, ppc_snapshot] = function_control_berthing_hosmc( ...
                    time, eta, nu, reference, dot_reference, ddot_reference, hosmc_state, PARAMETERS);
                fault_compensation = true;
                event_trigger_enabled = PARAMETERS.EVENT_TRIGGER.ENABLED;

            otherwise
                error('Unknown berthing mode: %s', mode_name);
        end

        fault_state = function_get_thruster_faults(time, PARAMETERS);
        if fault_state.active_schedule_index ~= previous_fault_index
            log_index = numel(RESULT.FAULT_LOG) + 1;
            RESULT.FAULT_LOG(log_index).time = time;
            RESULT.FAULT_LOG(log_index).schedule_index = fault_state.active_schedule_index;
            RESULT.FAULT_LOG(log_index).effectiveness = fault_state.effectiveness;
            RESULT.FAULT_LOG(log_index).bias = fault_state.bias;
            RESULT.FAULT_LOG(log_index).stuck_mask = fault_state.stuck_mask;
            RESULT.FAULT_LOG(log_index).stuck_value = fault_state.stuck_value;
            previous_fault_index = fault_state.active_schedule_index;
        end
        if fault_compensation
            tau_command_requested = (tau_desired - fault_state.bias) ./ max(fault_state.effectiveness, PARAMETERS.CONTROL.FAULT_MIN_EFFECTIVENESS);
            tau_command_requested(fault_state.stuck_mask) = fault_state.stuck_value(fault_state.stuck_mask);
        else
            tau_command_requested = tau_desired;
        end
        tau_command_requested = min(max(tau_command_requested, PARAMETERS.SHIP.TAU_MIN), PARAMETERS.SHIP.TAU_MAX);

        [tau_command, event_triggered, allocator_state] = function_allocate_event_triggered_thrust( ...
            tau_command_requested, time, allocator_state, PARAMETERS, event_trigger_enabled);
        tau_applied = function_apply_thruster_faults(tau_command, fault_state);
        disturbance = function_calculate_berthing_disturbance(time, eta, nu, PARAMETERS);

        RESULT.ETA(:, k) = eta;
        RESULT.NU(:, k) = nu;
        RESULT.REFERENCE(:, k) = reference;
        RESULT.REFERENCE_DOT(:, k) = dot_reference;
        RESULT.REFERENCE_DDOT(:, k) = ddot_reference;
        RESULT.ERROR(:, k) = error_inertial;
        RESULT.ERROR_BODY(:, k) = function_calculate_rotation_matrix(eta(3))' * [error_inertial(1); error_inertial(2); error_inertial(3)];
        RESULT.RHO(:, k) = ppc_snapshot.rho;
        RESULT.TRANSFORMED_ERROR(:, k) = ppc_snapshot.transformed_error;
        RESULT.TAU_DESIRED(:, k) = tau_desired;
        RESULT.TAU_COMMAND(:, k) = tau_command;
        RESULT.TAU_APPLIED(:, k) = tau_applied;
        RESULT.DISTURBANCE(:, k) = disturbance;
        RESULT.EVENT_TRIGGER(k) = event_triggered;
        RESULT.PHASE_INDEX(k) = phase_index;
        RESULT.PHASE_NAME(k) = phase_name;
        RESULT.DISTANCE_TO_BERTH(k) = norm(eta(1:2) - PARAMETERS.BERTHING.BERTH_POSE(1:2));
        RESULT.RELATIVE_SPEED(k) = norm(nu(1:2));
        RESULT.SLIDING_SURFACE(:, k) = aux.sliding_surface;
        RESULT.THRUSTER_EFFECTIVENESS(:, k) = fault_state.effectiveness;
        RESULT.THRUSTER_BIAS(:, k) = fault_state.bias;
        RESULT.FAULT_STUCK_MASK(:, k) = double(fault_state.stuck_mask);
        RESULT.HOLD_REGION_OCCUPANCY(k) = double(function_is_inside_berth_region(eta, nu, PARAMETERS));
        if event_triggered
            RESULT.TRIGGER_UPDATE_TIME(k) = time;
            if numel(allocator_state.inter_event_times) >= 1
                RESULT.TRIGGER_INTER_EVENT(k) = allocator_state.inter_event_times(end);
            end
        end

        [eta, nu] = function_simulate_berthing_dynamics(eta, nu, tau_applied, disturbance, PARAMETERS);
    end

    RESULT.PHASE_TRANSITIONS = phase_state.phase_transition_log;
    RESULT.EVENT_UPDATE_TIMES = allocator_state.update_times;
    RESULT.INTER_EVENT_TIMES = allocator_state.inter_event_times;
    RESULT.METRICS = function_compute_berthing_metrics(RESULT, PARAMETERS);
    RESULT.METRICS.event_update_count = allocator_state.update_count;
end
