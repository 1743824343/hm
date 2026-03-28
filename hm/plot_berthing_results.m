function plot_berthing_results(RESULTS, PARAMETERS)
    output_directory = PARAMETERS.OUTPUTS.RUN_DIRECTORY;
    scenario_names = unique(string(cellfun(@(r) r.SCENARIO_NAME, RESULTS, 'UniformOutput', false)));
    aggregate = function_aggregate_berthing_results(RESULTS);

    for scenario_index = 1:numel(scenario_names)
        scenario_name = scenario_names(scenario_index);
        scenario_results = RESULTS(strcmp(scenario_name, string(cellfun(@(r) r.SCENARIO_NAME, RESULTS, 'UniformOutput', false))));
        scenario_directory = fullfile(output_directory, char(scenario_name));
        if ~exist(scenario_directory, 'dir')
            mkdir(scenario_directory);
        end

        plot_scenario_top_view(scenario_results, PARAMETERS, scenario_directory);
        plot_scenario_phase_portrait(scenario_results, scenario_directory);
        plot_scenario_error_envelopes(scenario_results, PARAMETERS, scenario_directory);
        plot_scenario_heading_response(scenario_results, PARAMETERS, scenario_directory);
        plot_scenario_thrust_signals(scenario_results, scenario_directory);
        plot_scenario_trigger_instants(scenario_results, scenario_directory);
        plot_individual_method_figures(scenario_results, PARAMETERS, scenario_directory);
    end

    plot_aggregate_bar_charts(aggregate, output_directory);
end

function plot_scenario_top_view(RESULTS_SCENARIO, PARAMETERS, scenario_directory)
    colors = lines(numel(RESULTS_SCENARIO));
    labels = cellfun(@(r) strrep(r.MODE_NAME, '_', ' '), RESULTS_SCENARIO, 'UniformOutput', false);
    fig = figure('Visible', 'off');
    hold on;
    for i = 1:numel(RESULTS_SCENARIO)
        plot(RESULTS_SCENARIO{i}.ETA(1, :), RESULTS_SCENARIO{i}.ETA(2, :), 'LineWidth', 1.6, 'Color', colors(i, :));
    end
    plot(RESULTS_SCENARIO{1}.REFERENCE(1, :), RESULTS_SCENARIO{1}.REFERENCE(2, :), '--', 'Color', [0.25 0.25 0.25], 'LineWidth', 1.2);
    plot(PARAMETERS.BERTHING.BERTH_POSE(1), PARAMETERS.BERTHING.BERTH_POSE(2), 'ks', 'MarkerFaceColor', [0.95 0.85 0.2], 'MarkerSize', 9);
    draw_berth_box(PARAMETERS);
    quiver(PARAMETERS.BERTHING.BERTH_POSE(1), PARAMETERS.BERTHING.BERTH_POSE(2), cos(PARAMETERS.BERTHING.BERTH_POSE(3)), sin(PARAMETERS.BERTHING.BERTH_POSE(3)), 0.8, 'Color', [0.1 0.1 0.1], 'LineWidth', 1.5, 'MaxHeadSize', 1.2);
    grid on;
    axis equal;
    xlabel('x [m]');
    ylabel('y [m]');
    title(['Top-view trajectory: ' RESULTS_SCENARIO{1}.SCENARIO_DISPLAY_NAME]);
    legend([labels, {'reference', 'berth'}], 'Location', 'bestoutside');
    saveas(fig, fullfile(scenario_directory, 'top_view_trajectory.png'));
    close(fig);
end

function plot_individual_method_figures(RESULTS_SCENARIO, PARAMETERS, scenario_directory)
    for i = 1:numel(RESULTS_SCENARIO)
        result = RESULTS_SCENARIO{i};
        safe_method = strrep(result.MODE_NAME, '-', '_');
        plot_single_method_error_envelopes(result, scenario_directory, safe_method);
        plot_single_method_heading(result, PARAMETERS, scenario_directory, safe_method);
        plot_single_method_thrust_with_triggers(result, scenario_directory, safe_method);
    end
end

function plot_single_method_error_envelopes(RESULT, scenario_directory, safe_method)
    fig = figure('Visible', 'off');
    axis_names = {'x', 'y', 'yaw'};
    for axis_index = 1:3
        subplot(3, 1, axis_index);
        hold on;
        error_axis = RESULT.REFERENCE(axis_index, :) - RESULT.ETA(axis_index, :);
        rho = RESULT.RHO(axis_index, :);
        if axis_index == 3
            error_axis = rad2deg(arrayfun(@function_wrap_to_pi, error_axis));
            if all(isfinite(rho))
                rho = rad2deg(rho);
            end
            ylabel([axis_names{axis_index} ' error [deg]']);
        else
            ylabel([axis_names{axis_index} ' error [m]']);
        end
        if all(isfinite(rho))
            plot(RESULT.TIME, rho, '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.0);
            plot(RESULT.TIME, -rho, '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.0);
        end
        plot(RESULT.TIME, error_axis, 'b', 'LineWidth', 1.4);
        grid on;
        title([RESULT.MODE_NAME ' envelope: ' axis_names{axis_index}]);
    end
    xlabel('time [s]');
    saveas(fig, fullfile(scenario_directory, ['error_envelope_' safe_method '.png']));
    close(fig);
end

function plot_single_method_heading(RESULT, PARAMETERS, scenario_directory, safe_method)
    fig = figure('Visible', 'off');
    subplot(2, 1, 1);
    hold on;
    plot(RESULT.TIME, rad2deg(RESULT.ETA(3, :)), 'b', 'LineWidth', 1.4);
    plot(RESULT.TIME, rad2deg(RESULT.REFERENCE(3, :)), '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.1);
    ylabel('heading [deg]');
    title([RESULT.MODE_NAME ' heading response']);
    grid on;
    subplot(2, 1, 2);
    plot(RESULT.TIME, RESULT.RELATIVE_SPEED, 'b', 'LineWidth', 1.4);
    yline(PARAMETERS.BERTHING.TERMINAL_SPEED_MAX, '--k', 'terminal threshold');
    xlabel('time [s]');
    ylabel('speed [m/s]');
    grid on;
    saveas(fig, fullfile(scenario_directory, ['heading_response_' safe_method '.png']));
    close(fig);
end

function plot_single_method_thrust_with_triggers(RESULT, scenario_directory, safe_method)
    fig = figure('Visible', 'off');
    trigger_times = RESULT.TIME(RESULT.EVENT_TRIGGER > 0.5);
    for axis_index = 1:3
        subplot(3, 1, axis_index);
        hold on;
        plot(RESULT.TIME, RESULT.TAU_COMMAND(axis_index, :), 'b', 'LineWidth', 1.2);
        for j = 1:numel(trigger_times)
            xline(trigger_times(j), ':', 'Color', [0.75 0.2 0.2], 'LineWidth', 0.8);
        end
        ylabel(sprintf('\\tau_%d', axis_index));
        grid on;
    end
    xlabel('time [s]');
    saveas(fig, fullfile(scenario_directory, ['thrust_trigger_' safe_method '.png']));
    close(fig);
end

function draw_berth_box(PARAMETERS)
    berth_pose = PARAMETERS.BERTHING.BERTH_POSE;
    L = PARAMETERS.BERTHING.BERTH_REGION_HALF_LENGTH;
    W = PARAMETERS.BERTHING.BERTH_REGION_HALF_WIDTH;
    corners_body = [L, W; L, -W; -L, -W; -L, W; L, W]';
    rotation = function_calculate_rotation_matrix(berth_pose(3));
    corners_inertial = rotation(1:2, 1:2) * corners_body + berth_pose(1:2);
    plot(corners_inertial(1, :), corners_inertial(2, :), '-', 'Color', [0.1 0.4 0.1], 'LineWidth', 1.4);
end

function plot_scenario_phase_portrait(RESULTS_SCENARIO, scenario_directory)
    colors = lines(numel(RESULTS_SCENARIO));
    labels = cellfun(@(r) strrep(r.MODE_NAME, '_', ' '), RESULTS_SCENARIO, 'UniformOutput', false);
    fig = figure('Visible', 'off');
    subplot(1, 2, 1);
    hold on;
    for i = 1:numel(RESULTS_SCENARIO)
        position_error = vecnorm(RESULTS_SCENARIO{i}.ETA(1:2, :) - RESULTS_SCENARIO{i}.REFERENCE(1:2, :), 2, 1);
        surge_speed = RESULTS_SCENARIO{i}.NU(1, :);
        plot(position_error, surge_speed, 'LineWidth', 1.3, 'Color', colors(i, :));
    end
    xlabel('position error [m]');
    ylabel('surge speed u [m/s]');
    title('Phase portrait: position error vs surge speed');
    grid on;

    subplot(1, 2, 2);
    hold on;
    for i = 1:numel(RESULTS_SCENARIO)
        heading_error = RESULTS_SCENARIO{i}.REFERENCE(3, :) - RESULTS_SCENARIO{i}.ETA(3, :);
        heading_error = rad2deg(arrayfun(@function_wrap_to_pi, heading_error));
        yaw_rate = rad2deg(RESULTS_SCENARIO{i}.NU(3, :));
        plot(heading_error, yaw_rate, 'LineWidth', 1.3, 'Color', colors(i, :));
    end
    xlabel('heading error [deg]');
    ylabel('yaw rate r [deg/s]');
    title('Phase portrait: heading error vs yaw rate');
    grid on;
    legend(labels, 'Location', 'bestoutside');
    saveas(fig, fullfile(scenario_directory, 'phase_portrait.png'));
    close(fig);
end

function plot_scenario_error_envelopes(RESULTS_SCENARIO, PARAMETERS, scenario_directory)
    colors = lines(numel(RESULTS_SCENARIO));
    labels = cellfun(@(r) strrep(r.MODE_NAME, '_', ' '), RESULTS_SCENARIO, 'UniformOutput', false);
    axis_names = {'x', 'y', 'psi'};
    fig = figure('Visible', 'off');
    for axis_index = 1:3
        subplot(3, 1, axis_index);
        hold on;
        time = RESULTS_SCENARIO{1}.TIME;
        rho = RESULTS_SCENARIO{1}.RHO(axis_index, :);
        envelope_added = false;
        if all(isfinite(rho))
            if axis_index < 3
                plot(time, rho, '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.0);
                plot(time, -rho, '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.0);
            else
                plot(time, rad2deg(rho), '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.0);
                plot(time, -rad2deg(rho), '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.0);
            end
            envelope_added = true;
        end
        for i = 1:numel(RESULTS_SCENARIO)
            error_axis = RESULTS_SCENARIO{i}.REFERENCE(axis_index, :) - RESULTS_SCENARIO{i}.ETA(axis_index, :);
            if axis_index == 3
                error_axis = rad2deg(arrayfun(@function_wrap_to_pi, error_axis));
                ylabel(['e_' axis_names{axis_index} ' [deg]']);
            else
                ylabel(['e_' axis_names{axis_index} ' [m]']);
            end
            plot(time, error_axis, 'LineWidth', 1.3, 'Color', colors(i, :));
        end
        grid on;
        title(['Error envelope comparison: ' axis_names{axis_index}]);
        if axis_index == 1
            if envelope_added
                legend([labels, {'ppf envelope'}], 'Location', 'bestoutside');
            else
                legend(labels, 'Location', 'bestoutside');
            end
        end
    end
    xlabel('time [s]');
    saveas(fig, fullfile(scenario_directory, 'error_envelopes_vs_time.png'));
    close(fig);
end

function plot_scenario_heading_response(RESULTS_SCENARIO, PARAMETERS, scenario_directory)
    colors = lines(numel(RESULTS_SCENARIO));
    labels = cellfun(@(r) strrep(r.MODE_NAME, '_', ' '), RESULTS_SCENARIO, 'UniformOutput', false);
    fig = figure('Visible', 'off');
    subplot(2, 1, 1);
    hold on;
    for i = 1:numel(RESULTS_SCENARIO)
        plot(RESULTS_SCENARIO{i}.TIME, rad2deg(RESULTS_SCENARIO{i}.ETA(3, :)), 'LineWidth', 1.3, 'Color', colors(i, :));
    end
    plot(RESULTS_SCENARIO{1}.TIME, rad2deg(RESULTS_SCENARIO{1}.REFERENCE(3, :)), '--', 'Color', [0.3 0.3 0.3], 'LineWidth', 1.1);
    ylabel('heading [deg]');
    title(['Heading response: ' RESULTS_SCENARIO{1}.SCENARIO_DISPLAY_NAME]);
    grid on;
    legend([labels, {'reference'}], 'Location', 'bestoutside');

    subplot(2, 1, 2);
    hold on;
    for i = 1:numel(RESULTS_SCENARIO)
        plot(RESULTS_SCENARIO{i}.TIME, RESULTS_SCENARIO{i}.RELATIVE_SPEED, 'LineWidth', 1.3, 'Color', colors(i, :));
    end
    yline(PARAMETERS.BERTHING.TERMINAL_SPEED_MAX, '--k', 'terminal speed limit');
    xlabel('time [s]');
    ylabel('terminal speed proxy [m/s]');
    grid on;
    saveas(fig, fullfile(scenario_directory, 'heading_response.png'));
    close(fig);
end

function plot_scenario_thrust_signals(RESULTS_SCENARIO, scenario_directory)
    colors = lines(numel(RESULTS_SCENARIO));
    labels = cellfun(@(r) strrep(r.MODE_NAME, '_', ' '), RESULTS_SCENARIO, 'UniformOutput', false);
    fig = figure('Visible', 'off');
    for axis_index = 1:3
        subplot(3, 1, axis_index);
        hold on;
        for i = 1:numel(RESULTS_SCENARIO)
            plot(RESULTS_SCENARIO{i}.TIME, RESULTS_SCENARIO{i}.TAU_APPLIED(axis_index, :), 'LineWidth', 1.2, 'Color', colors(i, :));
        end
        ylabel(sprintf('\\tau_%d', axis_index));
        grid on;
    end
    xlabel('time [s]');
    legend(labels, 'Location', 'bestoutside');
    saveas(fig, fullfile(scenario_directory, 'thrust_signals.png'));
    close(fig);
end

function plot_scenario_trigger_instants(RESULTS_SCENARIO, scenario_directory)
    colors = lines(numel(RESULTS_SCENARIO));
    fig = figure('Visible', 'off');
    for i = 1:numel(RESULTS_SCENARIO)
        subplot(numel(RESULTS_SCENARIO), 1, i);
        stem(RESULTS_SCENARIO{i}.TIME, RESULTS_SCENARIO{i}.EVENT_TRIGGER, '.', 'Color', colors(i, :), 'MarkerSize', 8);
        ylim([-0.1 1.1]);
        ylabel('trigger');
        title(strrep(RESULTS_SCENARIO{i}.MODE_NAME, '_', ' '));
        grid on;
    end
    xlabel('time [s]');
    saveas(fig, fullfile(scenario_directory, 'trigger_instants.png'));
    close(fig);
end

function plot_aggregate_bar_charts(aggregate, output_directory)
    labels = cellstr(strrep(aggregate.methods, '_', ' '));
    metrics_matrix = [ ...
        aggregate.success_rate(:), ...
        aggregate.final_position_error_mean(:), ...
        aggregate.final_heading_error_mean(:), ...
        aggregate.control_effort_mean(:), ...
        aggregate.total_variation_mean(:), ...
        aggregate.trigger_count_mean(:), ...
        aggregate.wear_proxy_mean(:)];
    metric_titles = { ...
        'Success rate', ...
        'Final position error [m]', ...
        'Final heading error [deg]', ...
        'Control effort', ...
        'Total thrust variation', ...
        'Trigger count', ...
        'Wear proxy'};

    fig = figure('Visible', 'off');
    for metric_index = 1:size(metrics_matrix, 2)
        subplot(4, 2, metric_index);
        bar(metrics_matrix(:, metric_index), 'FaceColor', [0.2 0.5 0.7]);
        set(gca, 'XTickLabel', labels, 'XTickLabelRotation', 25);
        title(metric_titles{metric_index});
        grid on;
    end
    saveas(fig, fullfile(output_directory, 'method_comparison_bars.png'));
    close(fig);
end
