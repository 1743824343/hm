function PARAMETERS = berthing_config()
    PARAMETERS = struct();

    PARAMETERS.MODE = "autonomous_berthing";
    PARAMETERS.OUTPUTS = struct();
    PARAMETERS.OUTPUTS.ROOT = fullfile(pwd, 'outputs');
    PARAMETERS.OUTPUTS.RUN_NAME = ['autonomous_berthing_' datestr(now, 'yyyymmdd_HHMMSS')];
    PARAMETERS.OUTPUTS.SAVE_FIGURES = true;
    PARAMETERS.OUTPUTS.SAVE_WORKSPACE = true;

    PARAMETERS.SIMULATION = struct();
    PARAMETERS.SIMULATION.SAMPLING_TIME = 0.05;
    PARAMETERS.SIMULATION.TOTAL_TIME = 220;
    PARAMETERS.SIMULATION.TIME = 0:PARAMETERS.SIMULATION.SAMPLING_TIME:PARAMETERS.SIMULATION.TOTAL_TIME;
    PARAMETERS.SIMULATION.TOTAL_STEPS = numel(PARAMETERS.SIMULATION.TIME);
    PARAMETERS.SIMULATION.INITIAL_ETA = [-18; 8; pi / 2];
    PARAMETERS.SIMULATION.INITIAL_NU = [0; 0; 0];
    PARAMETERS.SIMULATION.INITIAL_STATE = [PARAMETERS.SIMULATION.INITIAL_ETA; zeros(3, 1); PARAMETERS.SIMULATION.INITIAL_NU];
    PARAMETERS.SIMULATION.DISTURBANCE_FREQUENCY_MAX = 2 * [1.2; 1.2; 1.5];

    PARAMETERS.SHIP = struct();
    PARAMETERS.SHIP.INERTIA_MATRIX = [25.8 0 0; 0 24.6612 1.0948; 0 1.0948 2.7600];
    PARAMETERS.SHIP.INERTIA_MATRIX_INVERSE = inv(PARAMETERS.SHIP.INERTIA_MATRIX);
    PARAMETERS.SHIP.TAU_MAX = [90; 70; 35];
    PARAMETERS.SHIP.TAU_MIN = -PARAMETERS.SHIP.TAU_MAX;
    PARAMETERS.SHIP.ALLOCATION_MATRIX = eye(3);

    PARAMETERS.BERTHING = struct();
    PARAMETERS.BERTHING.BERTH_POSE = [0; 0; 0];
    PARAMETERS.BERTHING.BERTH_REGION_HALF_LENGTH = 0.60;
    PARAMETERS.BERTHING.BERTH_REGION_HALF_WIDTH = 0.40;
    PARAMETERS.BERTHING.TERMINAL_SPEED_MAX = 0.08;
    PARAMETERS.BERTHING.HOLD_TIME_REQUIREMENT = 8.0;
    PARAMETERS.BERTHING.SUCCESS_POSITION_TOLERANCE = 0.35;
    PARAMETERS.BERTHING.SUCCESS_HEADING_TOLERANCE = deg2rad(4.0);
    PARAMETERS.BERTHING.SUCCESS_SPEED_TOLERANCE = 0.10;
    PARAMETERS.BERTHING.SETTLING_POSITION_TOLERANCE = 0.50;
    PARAMETERS.BERTHING.SETTLING_HEADING_TOLERANCE = deg2rad(5.0);
    PARAMETERS.BERTHING.SETTLING_SPEED_TOLERANCE = 0.12;
    PARAMETERS.BERTHING.APPROACH_DISTANCE = 10.0;
    PARAMETERS.BERTHING.ALIGNMENT_OFFSET = 2.5;
    PARAMETERS.BERTHING.DECEL_DISTANCE = 2.5;
    PARAMETERS.BERTHING.PHASE_DURATIONS = [70; 45; 55; 50];
    PARAMETERS.BERTHING.PHASE_SWITCH = struct();
    PARAMETERS.BERTHING.PHASE_SWITCH.APPROACH_DISTANCE = 3.2;
    PARAMETERS.BERTHING.PHASE_SWITCH.ALIGNMENT_HEADING_ERROR = deg2rad(8.0);
    PARAMETERS.BERTHING.PHASE_SWITCH.ALIGNMENT_LATERAL_ERROR = 0.55;
    PARAMETERS.BERTHING.PHASE_SWITCH.DECEL_DISTANCE = 0.75;
    PARAMETERS.BERTHING.PHASE_SWITCH.DECEL_SPEED = 0.18;

    PARAMETERS.PRESCRIBED_PERFORMANCE = struct();
    PARAMETERS.PRESCRIBED_PERFORMANCE.ENABLED = true;
    PARAMETERS.PRESCRIBED_PERFORMANCE.RHO0 = [20; 12; pi];
    PARAMETERS.PRESCRIBED_PERFORMANCE.RHO_INF = [0.20; 0.20; deg2rad(5.0)];
    PARAMETERS.PRESCRIBED_PERFORMANCE.DECAY = [0.020; 0.025; 0.012];
    PARAMETERS.PRESCRIBED_PERFORMANCE.EPSILON = 1e-4;

    PARAMETERS.CONTROL = struct();
    PARAMETERS.CONTROL.ANTI_CHATTERING_GAIN = [0.25; 0.25; 0.25];
    PARAMETERS.CONTROL.SETTLING_TIMES = [1.0; 3.0];
    PARAMETERS.CONTROL.PPC_LINEAR_GAIN = diag([0.70, 0.90, 1.10]);
    PARAMETERS.CONTROL.PPC_DAMPING_GAIN = diag([2.80, 2.60, 2.00]);
    PARAMETERS.CONTROL.HOSMC_LAMBDA = [0.90; 1.10; 0.95];
    PARAMETERS.CONTROL.HOSMC_K1 = [10.0; 9.0; 4.5];
    PARAMETERS.CONTROL.HOSMC_K2 = [8.0; 7.5; 3.8];
    PARAMETERS.CONTROL.HOSMC_LINEAR = [1.0; 1.0; 0.8];
    PARAMETERS.CONTROL.SMOOTHING = [0.08; 0.08; 0.05];
    PARAMETERS.CONTROL.FAULT_MIN_EFFECTIVENESS = 0.25;

    PARAMETERS.DISTURBANCE = struct();
    PARAMETERS.DISTURBANCE.ENABLED = true;
    PARAMETERS.DISTURBANCE.CURRENT_ENABLED = true;
    PARAMETERS.DISTURBANCE.CURRENT_INERTIAL = [0.20; -0.08; 0.00];
    PARAMETERS.DISTURBANCE.CURRENT_GAIN = diag([18, 20, 3]);
    PARAMETERS.DISTURBANCE.SLOWLY_VARYING_ENABLED = true;
    PARAMETERS.DISTURBANCE.SLOWLY_VARYING_AMPLITUDE = [10; 8; 3];
    PARAMETERS.DISTURBANCE.SLOWLY_VARYING_FREQUENCY = [0.045; 0.055; 0.035];
    PARAMETERS.DISTURBANCE.WAVE_ENABLED = true;
    PARAMETERS.DISTURBANCE.WAVE_AMPLITUDE = [4; 3; 1.2];
    PARAMETERS.DISTURBANCE.WAVE_FREQUENCY = [0.35; 0.42; 0.50];

    PARAMETERS.FAULTS = struct();
    PARAMETERS.FAULTS.ENABLED = true;
    PARAMETERS.FAULTS.SCHEDULE = create_fault_schedule();

    PARAMETERS.EVENT_TRIGGER = struct();
    PARAMETERS.EVENT_TRIGGER.ENABLED = true;
    PARAMETERS.EVENT_TRIGGER.RELATIVE_THRESHOLD = 0.18;
    PARAMETERS.EVENT_TRIGGER.ABSOLUTE_THRESHOLD = [1.5; 1.5; 0.8];
    PARAMETERS.EVENT_TRIGGER.MIN_INTER_EVENT = 0.60;
    PARAMETERS.EVENT_TRIGGER.MAX_INTER_EVENT = 2.50;

    PARAMETERS.EXPERIMENTS = { ...
        'Baseline-SMC', ...
        'PP-SMC', ...
        'FT-HOSMC', ...
        'PP-FT-HOSMC-ETTA'};

    PARAMETERS.SCENARIOS = create_scenarios();
end

function schedule = create_fault_schedule()
    schedule = repmat(struct( ...
        'start_time', 0, ...
        'end_time', inf, ...
        'effectiveness', [1; 1; 1], ...
        'bias', [0; 0; 0], ...
        'stuck_mask', [false; false; false], ...
        'stuck_value', [0; 0; 0]), 3, 1);

    schedule(1).start_time = 45;
    schedule(1).end_time = 120;
    schedule(1).effectiveness = [0.75; 1.00; 0.85];
    schedule(1).bias = [3.0; 0.0; 0.2];

    schedule(2).start_time = 120;
    schedule(2).end_time = 170;
    schedule(2).effectiveness = [0.60; 0.70; 1.00];
    schedule(2).bias = [4.0; -2.0; 0.0];

    schedule(3).start_time = 170;
    schedule(3).end_time = 220;
    schedule(3).effectiveness = [0.55; 0.70; 0.75];
    schedule(3).bias = [4.0; -2.0; 0.1];
    schedule(3).stuck_mask = [false; false; true];
    schedule(3).stuck_value = [0.0; 0.0; 0.5];
end

function scenarios = create_scenarios()
    scenarios = repmat(struct( ...
        'name', '', ...
        'display_name', '', ...
        'enable_disturbance', true, ...
        'enable_faults', true, ...
        'current_scale', 1.0, ...
        'slowly_varying_scale', 1.0, ...
        'wave_scale', 1.0, ...
        'fault_schedule_scale', 1.0), 4, 1);

    scenarios(1).name = 'nominal_berthing';
    scenarios(1).display_name = 'Nominal berthing';
    scenarios(1).enable_disturbance = false;
    scenarios(1).enable_faults = false;
    scenarios(1).current_scale = 0.0;
    scenarios(1).slowly_varying_scale = 0.0;
    scenarios(1).wave_scale = 0.0;

    scenarios(2).name = 'disturbance_only_berthing';
    scenarios(2).display_name = 'Disturbance-only berthing';
    scenarios(2).enable_disturbance = true;
    scenarios(2).enable_faults = false;
    scenarios(2).current_scale = 1.0;
    scenarios(2).slowly_varying_scale = 1.0;
    scenarios(2).wave_scale = 1.0;

    scenarios(3).name = 'fault_only_berthing';
    scenarios(3).display_name = 'Fault-only berthing';
    scenarios(3).enable_disturbance = false;
    scenarios(3).enable_faults = true;
    scenarios(3).current_scale = 0.0;
    scenarios(3).slowly_varying_scale = 0.0;
    scenarios(3).wave_scale = 0.0;

    scenarios(4).name = 'disturbance_composite_fault_berthing';
    scenarios(4).display_name = 'Disturbance + composite fault berthing';
    scenarios(4).enable_disturbance = true;
    scenarios(4).enable_faults = true;
    scenarios(4).current_scale = 1.0;
    scenarios(4).slowly_varying_scale = 1.0;
    scenarios(4).wave_scale = 1.0;
    scenarios(4).fault_schedule_scale = 1.0;
end
