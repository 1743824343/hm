function [tau, state_new, aux, ppc_snapshot] = function_control_berthing_hosmc(time, eta, nu, reference, dot_reference, ddot_reference, state, PARAMETERS)
    error_inertial = eta - reference;
    error_inertial(3) = function_wrap_to_pi(error_inertial(3));
    if isfield(PARAMETERS, 'PRESCRIBED_PERFORMANCE') && isfield(PARAMETERS.PRESCRIBED_PERFORMANCE, 'ENABLED') ...
            && PARAMETERS.PRESCRIBED_PERFORMANCE.ENABLED
        ppc_snapshot = function_prescribed_performance(error_inertial, time, PARAMETERS);
        transformed_error = ppc_snapshot.transformed_error;
    else
        ppc_snapshot = struct();
        ppc_snapshot.rho = inf(3, 1);
        ppc_snapshot.transformed_error = error_inertial;
        ppc_snapshot.normalized_error = error_inertial;
        transformed_error = error_inertial;
    end
    transformed_error(3) = min(max(transformed_error(3), -deg2rad(20)), deg2rad(20));
    rotation_matrix = function_calculate_rotation_matrix(eta(3));
    desired_nu = rotation_matrix' * (dot_reference - diag(PARAMETERS.CONTROL.HOSMC_LAMBDA) * transformed_error);
    desired_nu(3) = min(max(desired_nu(3), -0.5), 0.5);
    if time <= PARAMETERS.SIMULATION.SAMPLING_TIME
        desired_nu_dot = zeros(3, 1);
    else
        desired_nu_dot = (desired_nu - state.nu_ref_previous) / PARAMETERS.SIMULATION.SAMPLING_TIME;
    end
    desired_nu_dot(3) = min(max(desired_nu_dot(3), -0.6), 0.6);

    sliding_surface = nu - desired_nu;
    sat_surface = tanh(sliding_surface ./ PARAMETERS.CONTROL.SMOOTHING);
    st_dot = -PARAMETERS.CONTROL.HOSMC_K2 .* sat_surface;
    st_state = state.super_twisting_state + PARAMETERS.SIMULATION.SAMPLING_TIME * st_dot;
    st_state(3) = min(max(st_state(3), -0.8), 0.8);

    corrective_acceleration = -PARAMETERS.CONTROL.HOSMC_K1 .* sqrt(abs(sliding_surface) + 1e-6) .* sat_surface ...
        - PARAMETERS.CONTROL.HOSMC_LINEAR .* sliding_surface + st_state;

    coriolis = function_calculate_centripetal_matrix(nu(1), nu(2), nu(3));
    damping = function_calculate_damping_matrix(nu(1), nu(2), nu(3));
    tau = coriolis * nu + damping * nu + PARAMETERS.SHIP.INERTIA_MATRIX * (desired_nu_dot + corrective_acceleration);
    tau = min(max(tau, PARAMETERS.SHIP.TAU_MIN), PARAMETERS.SHIP.TAU_MAX);

    state_new = state;
    state_new.super_twisting_state = st_state;
    state_new.nu_ref_previous = desired_nu;

    aux = struct();
    aux.sliding_surface = sliding_surface;
end
