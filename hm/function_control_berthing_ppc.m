function [tau, state_new, aux, ppc_snapshot] = function_control_berthing_ppc(time, eta, nu, reference, dot_reference, ddot_reference, state, PARAMETERS)
    error_inertial = eta - reference;
    error_inertial(3) = function_wrap_to_pi(error_inertial(3));
    ppc_snapshot = function_prescribed_performance(error_inertial, time, PARAMETERS);

    transformed_error = ppc_snapshot.transformed_error;
    rotation_matrix = function_calculate_rotation_matrix(eta(3));
    desired_nu = rotation_matrix' * (dot_reference - PARAMETERS.CONTROL.PPC_LINEAR_GAIN * transformed_error);
    desired_nu_dot = (desired_nu - state.nu_ref_previous) / PARAMETERS.SIMULATION.SAMPLING_TIME;

    velocity_error = nu - desired_nu;
    coriolis = function_calculate_centripetal_matrix(nu(1), nu(2), nu(3));
    damping = function_calculate_damping_matrix(nu(1), nu(2), nu(3));
    feedforward = PARAMETERS.SHIP.INERTIA_MATRIX * desired_nu_dot + coriolis * nu + damping * nu;

    tau = feedforward - PARAMETERS.CONTROL.PPC_DAMPING_GAIN * velocity_error;
    tau = min(max(tau, PARAMETERS.SHIP.TAU_MIN), PARAMETERS.SHIP.TAU_MAX);

    state_new = state;
    state_new.nu_ref_previous = desired_nu;

    aux = struct();
    aux.sliding_surface = velocity_error;
end
