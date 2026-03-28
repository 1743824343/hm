function RESULTS = run_berthing_experiments()
    PARAMETERS = berthing_config();
    if ~exist(PARAMETERS.OUTPUTS.ROOT, 'dir')
        mkdir(PARAMETERS.OUTPUTS.ROOT);
    end

    run_directory = fullfile(PARAMETERS.OUTPUTS.ROOT, PARAMETERS.OUTPUTS.RUN_NAME);
    if ~exist(run_directory, 'dir')
        mkdir(run_directory);
    end
    PARAMETERS.OUTPUTS.RUN_DIRECTORY = run_directory;

    num_scenarios = numel(PARAMETERS.SCENARIOS);
    num_experiments = numel(PARAMETERS.EXPERIMENTS);
    RESULTS = cell(1, num_scenarios * num_experiments);
    result_index = 0;

    for scenario_index = 1:num_scenarios
        scenario_definition = PARAMETERS.SCENARIOS(scenario_index);
        PARAMETERS_SCENARIO = function_apply_berthing_scenario(PARAMETERS, scenario_definition);
        for experiment_index = 1:num_experiments
            mode_name = PARAMETERS.EXPERIMENTS{experiment_index};
            result_index = result_index + 1;
            RESULTS{result_index} = run_berthing_simulation(PARAMETERS_SCENARIO, mode_name, scenario_definition);
        end
    end

    plot_berthing_results(RESULTS, PARAMETERS);
    function_save_berthing_summary(RESULTS, PARAMETERS);
    function_save_berthing_logs(RESULTS, PARAMETERS);
    function_generate_berthing_summary_markdown(RESULTS, PARAMETERS);
    if PARAMETERS.OUTPUTS.SAVE_WORKSPACE
        save(fullfile(run_directory, 'berthing_workspace.mat'), 'RESULTS', 'PARAMETERS');
    end
end
