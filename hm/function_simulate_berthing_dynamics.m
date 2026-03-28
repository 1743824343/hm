function [eta_new, nu_new] = function_simulate_berthing_dynamics(eta, nu, tau, disturbance, PARAMETERS)
    dt = PARAMETERS.SIMULATION.SAMPLING_TIME;
    rotation_matrix = function_calculate_rotation_matrix(eta(3));
    damping = function_calculate_damping_matrix(nu(1), nu(2), nu(3));
    coriolis = function_calculate_centripetal_matrix(nu(1), nu(2), nu(3));

    eta_dot = rotation_matrix * nu;
    nu_dot = PARAMETERS.SHIP.INERTIA_MATRIX_INVERSE * (tau + disturbance - coriolis * nu - damping * nu);

    eta_new = eta + dt * eta_dot;
    eta_new(3) = function_wrap_to_pi(eta_new(3));
    nu_new = nu + dt * nu_dot;
end
