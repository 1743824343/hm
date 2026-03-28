function performance = function_prescribed_performance(error_vector, time, PARAMETERS)
    config = PARAMETERS.PRESCRIBED_PERFORMANCE;
    rho = config.RHO_INF + (config.RHO0 - config.RHO_INF) .* exp(-config.DECAY * time);
    rho = max(rho, config.RHO_INF + config.EPSILON);

    clipped_error = min(max(error_vector, -0.99 * rho), 0.99 * rho);
    normalized_error = clipped_error ./ rho;
    transformed_error = 0.5 * log((1 + normalized_error) ./ (1 - normalized_error));

    performance = struct();
    performance.rho = rho;
    performance.transformed_error = transformed_error;
    performance.normalized_error = normalized_error;
end
