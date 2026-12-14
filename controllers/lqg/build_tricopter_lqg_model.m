function model_path = build_tricopter_lqg_model()
% BUILD_TRICOPTER_LQG_MODEL Programmatically construct models/Tricopter_LQG.slx (R2026b).
%
% Architecture:
%   - Reference Step Mux (X, Y, Z, Yaw)
%   - Atomic Discrete Subsystem LQG_Controller (ts = 0.01 s, ert.tlc ready):
%       * Discrete LQR state-feedback with Yaw-frame Rz(psi)^T rotation
%       * Actuator Saturation [u_min, u_max]
%       * Discrete Kalman Predictor with Yaw thrust-tilt compensation driven by u_sat & y_meas
%   - 16-state 6-DOF Nonlinear Newton-Euler + Y-Frame Mixer + BLDC/Servo Lag Plant
%   - Independent 12-channel Band-Limited White Noise + Zero-Order Hold sampling

    proj_root  = setup_project();
    models_dir = fullfile(proj_root, 'models');
    if ~isfolder(models_dir)
        mkdir(models_dir);
    end
    addpath(models_dir);

    mdl_name   = 'Tricopter_LQG';
    model_path = fullfile(models_dir, [mdl_name '.slx']);

    if bdIsLoaded(mdl_name)
        close_system(mdl_name, 0);
    end
    if isfile(model_path)
        delete(model_path);
    end

    new_system(mdl_name);
    load_system(mdl_name);

    %% 1. Model Solver & Embedded Coder Configuration
    set_param(mdl_name, ...
        'SolverType',             'Fixed-step', ...
        'Solver',                 'ode4', ...
        'FixedStep',              'ts/5', ...
        'StartTime',              '0.0', ...
        'StopTime',               'T_sim', ...
        'EnableMultiTasking',     'off', ...
        'SampleTimeConstraint',   'Unconstrained', ...
        'SystemTargetFile',       'ert.tlc', ...
        'ProdHWDeviceType',       'ARM Compatible->ARM Cortex-M', ...
        'ReturnWorkspaceOutputs', 'on');

    %% 2. Top-Level Blocks
    add_block('simulink/Sources/From Workspace', [mdl_name '/Ref_Traj'], ...
        'VariableName',          'ref_traj', ...
        'SampleTime',            'ts', ...
        'Interpolate',           'on', ...
        'OutputAfterFinalValue', 'Holding final value', ...
        'Position',              [35, 115, 115, 155]);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_True'], ...
        'SampleTime', 'ts', ...
        'Position',   [70, 225, 105, 255]);

    add_mission_manager(mdl_name, [135, 95, 215, 175]);

    add_block('simulink/Sinks/Stop Simulation', [mdl_name '/Stop_Mission'], ...
        'Position', [245, 200, 280, 230]);

    sub_path = [mdl_name '/LQG_Controller'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub_path, ...
        'TreatAsAtomicUnit', 'on', ...
        'Position',          [220, 90, 350, 210]);
    Simulink.SubSystem.deleteContents(sub_path);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_Meas'], ...
        'SampleTime', 'ts', ...
        'Position',   [150, 285, 185, 315]);

    add_block('simulink/Sources/Step', [mdl_name '/Step_Dist'], ...
        'Time',       't_dist', ...
        'Before',     'zeros(4,1)', ...
        'After',      'd_ext', ...
        'SampleTime', 'ts', ...
        'Position',   [390, 20, 420, 50]);

    add_block('simulink/Math Operations/Sum', [mdl_name '/Sum_PlantIn'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '++', ...
        'Position',  [460, 90, 480, 130]);

    % Shared 6-DOF Nonlinear + Mixer + Actuator Lag Plant
    add_tricopter_6dof_plant(mdl_name, [530, 80, 670, 165]);

    add_block('simulink/Sources/Band-Limited White Noise', [mdl_name '/Sensor_Noise'], ...
        'Cov',            'noise_cov', ...
        'Ts',             'ts', ...
        'seed',           '23341 + (0:11)', ...
        'VectorParams1D', 'on', ...
        'Position',       [580, 215, 610, 245]);

    add_block('simulink/Math Operations/Sum', [mdl_name '/Sum_Noise'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '++', ...
        'Position',  [710, 85, 730, 125]);

    log_specs = {
        'Log_xref',    'x_ref',        [220,  20, 290,  45]
        'Log_xtrue',   'x_true',       [770,  40, 840,  65]
        'Log_wrotors', 'w_rotors',     [770, 120, 840, 145]
        'Log_alpha',   'alpha_actual', [770, 160, 840, 185]
        'Log_xhat',    'x_hat',        [430, 140, 500, 165]
        'Log_usat',    'u_sat',        [430,  55, 500,  80]
        'Log_uraw',    'u_raw',        [430, 185, 500, 210]
    };
    for i = 1:size(log_specs, 1)
        add_block('simulink/Sinks/To Workspace', [mdl_name '/' log_specs{i, 1}], ...
            'VariableName',  log_specs{i, 2}, ...
            'MaxDataPoints', 'inf', ...
            'SaveFormat',    'Timeseries', ...
            'SampleTime',    'ts', ...
            'Position',      log_specs{i, 3});
    end

    %% 3. Build Atomic Subsystem LQG_Controller
    add_block('simulink/Sources/In1', [sub_path '/y_meas'], 'Port', '1', 'Position', [30, 280, 60, 294]);
    add_block('simulink/Sources/In1', [sub_path '/x_ref'],  'Port', '2', 'Position', [30,  80, 60,  94]);

    add_block('simulink/Sinks/Out1', [sub_path '/u_sat'], 'Port', '1', 'Position', [740, 113, 770, 127]);
    add_block('simulink/Sinks/Out1', [sub_path '/x_hat'], 'Port', '2', 'Position', [740, 283, 770, 297]);
    add_block('simulink/Sinks/Out1', [sub_path '/u_raw'], 'Port', '3', 'Position', [740,  53, 770,  67]);

    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_Mref'], ...
        'Gain',           'M_ref', ...
        'Multiplication', 'Matrix(K*u)', ...
        'SampleTime',     'ts', ...
        'Position',       [120, 68, 175, 102]);

    add_block('simulink/Math Operations/Sum', [sub_path '/Sum_Err'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '+-', ...
        'Position',  [260, 100, 280, 140]);

    rot_err_blk = [sub_path '/Rot_Err_E2B'];
    add_block('simulink/User-Defined Functions/MATLAB Function', rot_err_blk, ...
        'Position', [320, 96, 390, 144]);
    set_chart_script(rot_err_blk, strjoin({
        'function e_b = Rot_Err_E2B(e_in, x_hat)'
        'psi = x_hat(6); cp = cos(psi); sp = sin(psi);'
        'e_b = e_in;'
        'e_b(1) =  cp * e_in(1) + sp * e_in(2);'
        'e_b(2) = -sp * e_in(1) + cp * e_in(2);'
        'e_b(7) =  cp * e_in(7) + sp * e_in(8);'
        'e_b(8) = -sp * e_in(7) + cp * e_in(8);'
        'end'
    }, newline));

    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_Klqr'], ...
        'Gain',           '-K_lqr', ...
        'Multiplication', 'Matrix(K*u)', ...
        'SampleTime',     'ts', ...
        'Position',       [430, 102, 495, 138]);

    add_block('simulink/Discontinuities/Saturation', [sub_path '/Sat_Actuator'], ...
        'LowerLimit', 'u_min', ...
        'UpperLimit', 'u_max', ...
        'SampleTime', 'ts', ...
        'Position',   [570, 105, 600, 135]);

    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_xhat'], ...
        'InitialCondition', 'zeros(12,1)', ...
        'SampleTime',       'ts', ...
        'Position',         [445, 272, 480, 308]);

    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_Akalman'], ...
        'Gain',           'A_kalman', ...
        'Multiplication', 'Matrix(K*u)', ...
        'SampleTime',     'ts', ...
        'Position',       [120, 200, 175, 235]);

    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_Bd'], ...
        'Gain',           'Bd', ...
        'Multiplication', 'Matrix(K*u)', ...
        'SampleTime',     'ts', ...
        'Position',       [120, 250, 175, 285]);

    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_Lpred'], ...
        'Gain',           'L_pred', ...
        'Multiplication', 'Matrix(K*u)', ...
        'SampleTime',     'ts', ...
        'Position',       [120, 305, 175, 340]);

    add_block('simulink/Math Operations/Sum', [sub_path '/Sum_Kalman'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '+++', ...
        'Position',  [235, 245, 255, 315]);

    add_block('simulink/Sources/Constant', [sub_path '/Const_KComp'], ...
        'Value',      'p_kcomp', ...
        'SampleTime', 'ts', ...
        'Position',   [215, 355, 275, 380]);

    kcomp_blk = [sub_path '/Kalman_Yaw_Comp'];
    add_block('simulink/User-Defined Functions/MATLAB Function', kcomp_blk, ...
        'Position', [305, 260, 405, 325]);
    set_chart_script(kcomp_blk, strjoin({
        'function x_next = Kalman_Yaw_Comp(x_lin, x_hat, u_sat, p_kcomp)'
        'g_v  = p_kcomp(1);'
        'Ft   = p_kcomp(2);'
        'm_v  = p_kcomp(3);'
        'ts_v = p_kcomp(4);'
        'psi  = x_hat(6); cp = cos(psi); sp = sin(psi);'
        'ax_lin = g_v * x_hat(5);'
        'ay_lin = -g_v * x_hat(4) + (Ft / m_v) * u_sat(4);'
        'dax = (cp * ax_lin - sp * ay_lin) - ax_lin;'
        'day = (sp * ax_lin + cp * ay_lin) - ay_lin;'
        'x_next = x_lin;'
        'x_next(1) = x_next(1) + 0.5 * ts_v * ts_v * dax;'
        'x_next(2) = x_next(2) + 0.5 * ts_v * ts_v * day;'
        'x_next(7) = x_next(7) + ts_v * dax;'
        'x_next(8) = x_next(8) + ts_v * day;'
        'end'
    }, newline));

    %% 4. Wire Internal LQG_Controller Connections
    add_line(sub_path, 'x_ref/1',           'Gain_Mref/1');
    add_line(sub_path, 'Delay_xhat/1',      'Sum_Err/1');
    add_line(sub_path, 'Gain_Mref/1',       'Sum_Err/2');
    add_line(sub_path, 'Sum_Err/1',         'Rot_Err_E2B/1');
    add_line(sub_path, 'Delay_xhat/1',      'Rot_Err_E2B/2');
    add_line(sub_path, 'Rot_Err_E2B/1',     'Gain_Klqr/1');
    add_line(sub_path, 'Gain_Klqr/1',       'Sat_Actuator/1');
    add_line(sub_path, 'Gain_Klqr/1',       'u_raw/1');
    add_line(sub_path, 'Sat_Actuator/1',    'u_sat/1');

    add_line(sub_path, 'Delay_xhat/1',      'Gain_Akalman/1');
    add_line(sub_path, 'Delay_xhat/1',      'Kalman_Yaw_Comp/2');
    add_line(sub_path, 'Delay_xhat/1',      'x_hat/1');
    add_line(sub_path, 'Gain_Akalman/1',    'Sum_Kalman/1');
    add_line(sub_path, 'Sat_Actuator/1',    'Gain_Bd/1');
    add_line(sub_path, 'Gain_Bd/1',         'Sum_Kalman/2');
    add_line(sub_path, 'y_meas/1',          'Gain_Lpred/1');
    add_line(sub_path, 'Gain_Lpred/1',      'Sum_Kalman/3');
    add_line(sub_path, 'Sum_Kalman/1',      'Kalman_Yaw_Comp/1');
    add_line(sub_path, 'Sat_Actuator/1',    'Kalman_Yaw_Comp/3');
    add_line(sub_path, 'Const_KComp/1',     'Kalman_Yaw_Comp/4');
    add_line(sub_path, 'Kalman_Yaw_Comp/1', 'Delay_xhat/1');

    %% 5. Wire Top-Level Connections
    add_line(mdl_name, 'ZOH_True/1',             'Mission_Manager/1');
    add_line(mdl_name, 'Ref_Traj/1',             'Mission_Manager/2');
    add_line(mdl_name, 'Mission_Manager/1',      'LQG_Controller/2');
    add_line(mdl_name, 'Mission_Manager/1',      'Log_xref/1');
    add_line(mdl_name, 'Mission_Manager/2',      'Stop_Mission/1');

    add_line(mdl_name, 'LQG_Controller/1',       'Sum_PlantIn/1');
    add_line(mdl_name, 'LQG_Controller/1',       'Log_usat/1');
    add_line(mdl_name, 'LQG_Controller/2',       'Log_xhat/1');
    add_line(mdl_name, 'LQG_Controller/3',       'Log_uraw/1');

    add_line(mdl_name, 'Step_Dist/1',            'Sum_PlantIn/2');
    add_line(mdl_name, 'Sum_PlantIn/1',          'Tricopter_6DOF_Plant/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'Sum_Noise/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'Log_xtrue/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'ZOH_True/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/2', 'Log_wrotors/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/3', 'Log_alpha/1');
    add_line(mdl_name, 'Sensor_Noise/1',         'Sum_Noise/2');
    add_line(mdl_name, 'Sum_Noise/1',            'ZOH_Meas/1');
    add_line(mdl_name, 'ZOH_Meas/1',             'LQG_Controller/1');

    %% 6. Auto-Arrange Diagrams & Save
    Simulink.BlockDiagram.arrangeSystem(sub_path);
    Simulink.BlockDiagram.arrangeSystem(mdl_name);

    save_system(mdl_name, model_path);
    close_system(mdl_name, 0);

    fprintf('Successfully built 6-DOF Simulink model: %s\n', model_path);
end

function set_chart_script(blk_path, script_str)
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_path);
    if isempty(ch)
        error('Could not locate Stateflow.EMChart at %s', blk_path);
    end
    ch.Script = script_str;
end
