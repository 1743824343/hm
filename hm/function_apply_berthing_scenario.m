function PARAMETERS_SCENARIO = function_apply_berthing_scenario(PARAMETERS, scenario_definition)
    PARAMETERS_SCENARIO = PARAMETERS;
    PARAMETERS_SCENARIO.ACTIVE_SCENARIO = scenario_definition;

    PARAMETERS_SCENARIO.DISTURBANCE.ENABLED = scenario_definition.enable_disturbance;
    PARAMETERS_SCENARIO.DISTURBANCE.CURRENT_ENABLED = scenario_definition.enable_disturbance;
    PARAMETERS_SCENARIO.DISTURBANCE.SLOWLY_VARYING_ENABLED = scenario_definition.enable_disturbance;
    PARAMETERS_SCENARIO.DISTURBANCE.WAVE_ENABLED = scenario_definition.enable_disturbance;
    PARAMETERS_SCENARIO.DISTURBANCE.CURRENT_SCALE = scenario_definition.current_scale;
    PARAMETERS_SCENARIO.DISTURBANCE.SLOWLY_VARYING_SCALE = scenario_definition.slowly_varying_scale;
    PARAMETERS_SCENARIO.DISTURBANCE.WAVE_SCALE = scenario_definition.wave_scale;

    PARAMETERS_SCENARIO.FAULTS.ENABLED = scenario_definition.enable_faults;
    PARAMETERS_SCENARIO.FAULTS.SCHEDULE = function_scale_fault_schedule(PARAMETERS.FAULTS.SCHEDULE, scenario_definition.fault_schedule_scale);
end

function scaled_schedule = function_scale_fault_schedule(schedule, scale_factor)
    scaled_schedule = schedule;
    for i = 1:numel(schedule)
        scaled_schedule(i).effectiveness = 1 - scale_factor * (1 - schedule(i).effectiveness);
        scaled_schedule(i).bias = scale_factor * schedule(i).bias;
        if scale_factor <= 0
            scaled_schedule(i).stuck_mask = false(size(schedule(i).stuck_mask));
            scaled_schedule(i).stuck_value = zeros(size(schedule(i).stuck_value));
        end
    end
end
