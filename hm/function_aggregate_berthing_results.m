function aggregate = function_aggregate_berthing_results(RESULTS)
    method_names = unique(string(cellfun(@(r) r.MODE_NAME, RESULTS, 'UniformOutput', false)));
    aggregate = struct();
    aggregate.methods = method_names;
    aggregate.success_rate = zeros(size(method_names));
    aggregate.final_position_error_mean = zeros(size(method_names));
    aggregate.final_heading_error_mean = zeros(size(method_names));
    aggregate.settling_time_mean = zeros(size(method_names));
    aggregate.control_effort_mean = zeros(size(method_names));
    aggregate.total_variation_mean = zeros(size(method_names));
    aggregate.trigger_count_mean = zeros(size(method_names));
    aggregate.mean_inter_event_time_mean = zeros(size(method_names));
    aggregate.wear_proxy_mean = zeros(size(method_names));

    for i = 1:numel(method_names)
        mask = strcmp(method_names(i), string(cellfun(@(r) r.MODE_NAME, RESULTS, 'UniformOutput', false)));
        method_results = RESULTS(mask);
        metrics = cellfun(@(r) r.METRICS, method_results, 'UniformOutput', false);
        aggregate.success_rate(i) = mean(cellfun(@(m) m.success, metrics));
        aggregate.final_position_error_mean(i) = mean(cellfun(@(m) m.final_position_error, metrics));
        aggregate.final_heading_error_mean(i) = mean(cellfun(@(m) m.final_heading_error_deg, metrics));
        aggregate.settling_time_mean(i) = mean_valid(cellfun(@(m) m.settling_time, metrics));
        aggregate.control_effort_mean(i) = mean(cellfun(@(m) m.control_effort, metrics));
        aggregate.total_variation_mean(i) = mean(cellfun(@(m) m.total_variation, metrics));
        aggregate.trigger_count_mean(i) = mean(cellfun(@(m) m.trigger_count, metrics));
        aggregate.mean_inter_event_time_mean(i) = mean_valid(cellfun(@(m) m.mean_inter_event_time, metrics));
        aggregate.wear_proxy_mean(i) = mean(cellfun(@(m) m.wear_proxy, metrics));
    end
end

function value = mean_valid(values)
    finite_values = values(isfinite(values));
    if isempty(finite_values)
        value = NaN;
    else
        value = mean(finite_values);
    end
end
