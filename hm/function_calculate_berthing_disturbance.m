function disturbance = function_calculate_berthing_disturbance(time, eta, nu, PARAMETERS)
    if ~PARAMETERS.DISTURBANCE.ENABLED
        disturbance = zeros(3, 1);
        return;
    end

    disturbance = zeros(3, 1);
    rotation_matrix = function_calculate_rotation_matrix(eta(3));

    if PARAMETERS.DISTURBANCE.CURRENT_ENABLED
        current_body = rotation_matrix' * PARAMETERS.DISTURBANCE.CURRENT_INERTIAL;
        disturbance = disturbance + PARAMETERS.DISTURBANCE.CURRENT_SCALE * PARAMETERS.DISTURBANCE.CURRENT_GAIN * (current_body - nu);
    end

    if PARAMETERS.DISTURBANCE.SLOWLY_VARYING_ENABLED
        amplitude = PARAMETERS.DISTURBANCE.SLOWLY_VARYING_AMPLITUDE;
        frequency = PARAMETERS.DISTURBANCE.SLOWLY_VARYING_FREQUENCY;
        disturbance = disturbance + PARAMETERS.DISTURBANCE.SLOWLY_VARYING_SCALE * amplitude .* sin(frequency * time + [0.1; 1.2; -0.5]);
    end

    if PARAMETERS.DISTURBANCE.WAVE_ENABLED
        wave_amplitude = PARAMETERS.DISTURBANCE.WAVE_AMPLITUDE;
        wave_frequency = PARAMETERS.DISTURBANCE.WAVE_FREQUENCY;
        disturbance = disturbance + PARAMETERS.DISTURBANCE.WAVE_SCALE * wave_amplitude .* sin(wave_frequency * time + [0.0; 0.4; 0.9]);
    end
end
