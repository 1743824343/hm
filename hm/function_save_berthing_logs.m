function function_save_berthing_logs(RESULTS, PARAMETERS)
    logs_directory = fullfile(PARAMETERS.OUTPUTS.RUN_DIRECTORY, 'logs');
    if ~exist(logs_directory, 'dir')
        mkdir(logs_directory);
    end

    for i = 1:numel(RESULTS)
        result = RESULTS{i};
        base_name = [result.SCENARIO_NAME '_' strrep(result.MODE_NAME, '-', '_')];
        save_phase_log(result, fullfile(logs_directory, [base_name '_phase_log.csv']));
        save_fault_log(result, fullfile(logs_directory, [base_name '_fault_log.csv']));
        save_event_log(result, fullfile(logs_directory, [base_name '_event_log.csv']));
    end
end

function save_phase_log(result, output_file)
    file_id = fopen(output_file, 'w');
    fprintf(file_id, 'time,phase_index,phase_name\n');
    for k = 1:numel(result.PHASE_TRANSITIONS)
        fprintf(file_id, '%.6f,%d,%s\n', result.PHASE_TRANSITIONS(k).time, result.PHASE_TRANSITIONS(k).phase_index, char(result.PHASE_TRANSITIONS(k).phase_name));
    end
    fclose(file_id);
end

function save_fault_log(result, output_file)
    file_id = fopen(output_file, 'w');
    fprintf(file_id, 'time,schedule_index,effectiveness_1,effectiveness_2,effectiveness_3,bias_1,bias_2,bias_3,stuck_1,stuck_2,stuck_3,stuck_value_1,stuck_value_2,stuck_value_3\n');
    for k = 1:numel(result.FAULT_LOG)
        if isempty(result.FAULT_LOG(k).effectiveness)
            continue;
        end
        fprintf(file_id, '%.6f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%.6f,%.6f,%.6f\n', ...
            result.FAULT_LOG(k).time, ...
            result.FAULT_LOG(k).schedule_index, ...
            result.FAULT_LOG(k).effectiveness(1), result.FAULT_LOG(k).effectiveness(2), result.FAULT_LOG(k).effectiveness(3), ...
            result.FAULT_LOG(k).bias(1), result.FAULT_LOG(k).bias(2), result.FAULT_LOG(k).bias(3), ...
            result.FAULT_LOG(k).stuck_mask(1), result.FAULT_LOG(k).stuck_mask(2), result.FAULT_LOG(k).stuck_mask(3), ...
            result.FAULT_LOG(k).stuck_value(1), result.FAULT_LOG(k).stuck_value(2), result.FAULT_LOG(k).stuck_value(3));
    end
    fclose(file_id);
end

function save_event_log(result, output_file)
    file_id = fopen(output_file, 'w');
    fprintf(file_id, 'event_time,inter_event_time\n');
    event_times = result.EVENT_UPDATE_TIMES(:);
    inter_event_times = result.INTER_EVENT_TIMES(:);
    for k = 1:numel(event_times)
        fprintf(file_id, '%.6f,%.6f\n', event_times(k), inter_event_times(k));
    end
    fclose(file_id);
end
