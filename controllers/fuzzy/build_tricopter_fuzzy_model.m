function model_path = build_tricopter_fuzzy_model()
% BUILD_TRICOPTER_FUZZY_MODEL Programmatically construct models/Tricopter_Fuzzy_PD.slx (R2026b).
%
% Architecture (100% model-free Fuzzy PD + optional PT1 LPF, zero Kalman):
%   - From Workspace reference (`ref_traj`) + closed-loop Mission_Manager (auto Stop Simulation)
%   - Atomic Discrete Subsystem Fuzzy_PD_Controller (ts = 0.01 s, ert.tlc ready):
%       * Optional cascaded XY outer loop (use_xy_outer = 1) with Rz(psi)^T rotation & PT1 LPF_XY
%       * Inner 4-channel [Z, Roll, Pitch, Yaw] PT1 LPF_Error (tau_f == 0 -> pass-through)
%       * 4-channel inner [Z, Roll, Pitch, Yaw] 49-rule Sugeno Fuzzy PD
%       * Actuator Saturation [u_min, u_max]
%   - 16-state 6-DOF Nonlinear Newton-Euler + Y-Frame Mixer + BLDC/Servo Lag Plant
%   - Independent 12-channel Band-Limited White Noise + Zero-Order Hold sampling

    proj_root  = setup_project();
    models_dir = fullfile(proj_root, 'models');
    if ~isfolder(models_dir)
        mkdir(models_dir);
    end
    addpath(models_dir);

    build_fuzzy_fis();
    load_system('fuzblock');

    old_mdl  = 'Tricopter_Fuzzy';
    old_path = fullfile(models_dir, [old_mdl '.slx']);
    if bdIsLoaded(old_mdl), close_system(old_mdl, 0); end
    if isfile(old_path), delete(old_path); end

    mdl_name   = 'Tricopter_Fuzzy_PD';
    model_path = fullfile(models_dir, [mdl_name '.slx']);

    if bdIsLoaded(mdl_name), close_system(mdl_name, 0); end
    if isfile(model_path), delete(model_path); end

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

    sub_path = [mdl_name '/Fuzzy_PD_Controller'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub_path, ...
        'TreatAsAtomicUnit', 'on', ...
        'Position',          [285, 85, 425, 205]);
    Simulink.SubSystem.deleteContents(sub_path);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_Meas'], ...
        'SampleTime', 'ts', ...
        'Position',   [205, 285, 240, 315]);

    add_block('simulink/Sources/Step', [mdl_name '/Step_Dist'], ...
        'Time',       't_dist', ...
        'Before',     'zeros(4,1)', ...
        'After',      'd_ext', ...
        'SampleTime', 'ts', ...
        'Position',   [455, 20, 485, 50]);

    add_block('simulink/Math Operations/Sum', [mdl_name '/Sum_PlantIn'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '++', ...
        'Position',  [520, 90, 540, 130]);

    add_tricopter_6dof_plant(mdl_name, [590, 80, 730, 165]);

    add_block('simulink/Sources/Band-Limited White Noise', [mdl_name '/Sensor_Noise'], ...
        'Cov',            'noise_cov', ...
        'Ts',             'ts', ...
        'seed',           '23341 + (0:11)', ...
        'VectorParams1D', 'on', ...
        'Position',       [640, 215, 670, 245]);

    add_block('simulink/Math Operations/Sum', [mdl_name '/Sum_Noise'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '++', ...
        'Position',  [770, 85, 790, 125]);

    log_specs = {
        'Log_xref',    'x_ref',        [285,  20, 355,  45]
        'Log_xtrue',   'x_true',       [830,  40, 900,  65]
        'Log_wrotors', 'w_rotors',     [830, 120, 900, 145]
        'Log_alpha',   'alpha_actual', [830, 160, 900, 185]
        'Log_ymeas',   'y_meas',       [285, 285, 355, 310]
        'Log_usat',    'u_sat',        [490,  55, 560,  80]
        'Log_uraw',    'u_raw',        [490, 185, 560, 210]
    };
    for i = 1:size(log_specs, 1)
        add_block('simulink/Sinks/To Workspace', [mdl_name '/' log_specs{i, 1}], ...
            'VariableName',  log_specs{i, 2}, ...
            'MaxDataPoints', 'inf', ...
            'SaveFormat',    'Timeseries', ...
            'SampleTime',    'ts', ...
            'Position',      log_specs{i, 3});
    end

    %% 3. Build Atomic Subsystem Fuzzy_PD_Controller (Model-Free Fuzzy PD + PT1 LPF)
    add_block('simulink/Sources/In1',  [sub_path '/y_meas'], 'Port', '1', 'Position', [30, 200, 60, 214]);
    add_block('simulink/Sources/In1',  [sub_path '/x_ref'],  'Port', '2', 'Position', [30,  80, 60,  94]);

    add_block('simulink/Sinks/Out1', [sub_path '/u_sat'], 'Port', '1', 'Position', [880, 113, 910, 127]);
    add_block('simulink/Sinks/Out1', [sub_path '/u_raw'], 'Port', '2', 'Position', [880,  53, 910,  67]);

    add_block('simulink/Sources/Constant', [sub_path '/Const_ts'], ...
        'Value',      'ts', ...
        'SampleTime', 'ts', ...
        'Position',   [120, 235, 165, 255]);

    % Outer XY Position Loop + Discrete PT1 LPF
    oxy_blk = [sub_path '/Outer_XY_Error'];
    add_block('simulink/User-Defined Functions/MATLAB Function', oxy_blk, ...
        'Position', [120, 320, 220, 390]);
    set_emchart_script(oxy_blk, strjoin({
        'function e_xy_b = Outer_XY_Error(x_ref, y_meas)'
        '% Transform Earth horizontal error [dx; dy] into yaw-aligned body frame.'
        'ex  = x_ref(1) - y_meas(1);'
        'ey  = x_ref(2) - y_meas(2);'
        'psi = y_meas(6);'
        'cp  = cos(psi); sp = sin(psi);'
        'e_xy_b = [cp * ex + sp * ey; -sp * ex + cp * ey];'
        'end'
    }, newline), struct('x_ref', '4', 'y_meas', '12', 'e_xy_b', '2'));

    add_block('simulink/Sources/Constant', [sub_path '/Const_tauf_xy'], ...
        'Value',      'tau_f_xy', ...
        'SampleTime', 'ts', ...
        'Position',   [120, 405, 185, 425]);

    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_ef_xy'], ...
        'InitialCondition', 'zeros(2,1)', ...
        'SampleTime',       'ts', ...
        'Position',         [235, 405, 270, 435]);

    lpf_xy_blk = [sub_path '/LPF_XY'];
    add_block('simulink/User-Defined Functions/MATLAB Function', lpf_xy_blk, ...
        'Position', [240, 315, 325, 395]);
    set_emchart_script(lpf_xy_blk, strjoin({
        'function ef_xy = LPF_XY(e_xy, ef_prev, tau_f_xy, ts)'
        '% Discrete 1st-order PT1 low-pass filter on outer XY errors (tau_f_xy == 0 -> pass-through).'
        'ef_xy = zeros(2, 1);'
        'for i = 1:2'
        '    if tau_f_xy(i) > 0'
        '        a = tau_f_xy(i) / (tau_f_xy(i) + ts);'
        '        ef_xy(i) = a * ef_prev(i) + (1 - a) * e_xy(i);'
        '    else'
        '        ef_xy(i) = e_xy(i);'
        '    end'
        'end'
        'end'
    }, newline), struct('e_xy', '2', 'ef_prev', '2', 'tau_f_xy', '2', 'ts', '1', 'ef_xy', '2'));

    add_block('simulink/Signal Routing/Demux', [sub_path '/Demux_XY'], ...
        'Outputs',  '2', ...
        'Position', [360, 320, 365, 395]);

    build_fuzzy_siso_channel(sub_path, 'Fuzzy_X', 'Ce_xy(1)', 'Cd_xy(1)', 'C0_xy(1)', [410, 315, 480, 350]);
    build_fuzzy_siso_channel(sub_path, 'Fuzzy_Y', 'Ce_xy(2)', 'Cd_xy(2)', 'C0_xy(2)', [410, 370, 480, 405]);

    add_block('simulink/Sources/Constant', [sub_path '/Const_UseXY'], ...
        'Value',      'use_xy_outer', ...
        'SampleTime', 'ts', ...
        'Position',   [120, 460, 185, 485]);

    sel_ref_blk = [sub_path '/Select_Inner_Ref'];
    add_block('simulink/User-Defined Functions/MATLAB Function', sel_ref_blk, ...
        'Position', [525, 315, 635, 405]);
    set_emchart_script(sel_ref_blk, strjoin({
        'function inner_ref = Select_Inner_Ref(x_ref, theta_cmd, phi_cmd, use_xy_outer)'
        '% If use_xy_outer > 0.5: x_ref = [X, Y, Z, Yaw] -> inner [Z, phi_cmd, theta_cmd, Yaw].'
        '% Else: x_ref is direct inner [Z, Roll, Pitch, Yaw].'
        'if use_xy_outer > 0.5'
        '    phi_lim   = max(-0.35, min(0.35, phi_cmd));'
        '    theta_lim = max(-0.35, min(0.35, theta_cmd));'
        '    inner_ref = [x_ref(3); phi_lim; theta_lim; x_ref(4)];'
        'else'
        '    inner_ref = x_ref;'
        'end'
        'end'
    }, newline), struct('x_ref', '4', 'theta_cmd', '1', 'phi_cmd', '1', 'use_xy_outer', '1', 'inner_ref', '4'));

    % Inner [Z, Roll, Pitch, Yaw] Loop + Discrete PT1 LPF
    add_block('simulink/Signal Routing/Selector', [sub_path '/Selector_ZAtt'], ...
        'NumberOfDimensions', '1', ...
        'IndexMode',          'One-based', ...
        'IndexOptions',       'Index vector (dialog)', ...
        'Indices',            '[3 4 5 6]', ...
        'InputPortWidth',     '12', ...
        'Position',           [120, 145, 160, 185]);

    add_block('simulink/Math Operations/Sum', [sub_path '/Sum_Error'], ...
        'IconShape', 'rectangular', ...
        'Inputs',    '+-', ...
        'Position',  [225,  90, 245, 130]);

    add_block('simulink/Sources/Constant', [sub_path '/Const_tauf'], ...
        'Value',      'tau_f', ...
        'SampleTime', 'ts', ...
        'Position',   [215, 175, 265, 195]);

    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_ef'], ...
        'InitialCondition', 'zeros(4,1)', ...
        'SampleTime',       'ts', ...
        'Position',         [280, 175, 315, 205]);

    lpf_blk = [sub_path '/LPF_Error'];
    add_block('simulink/User-Defined Functions/MATLAB Function', lpf_blk, ...
        'Position', [285,  80, 365, 155]);
    set_emchart_script(lpf_blk, strjoin({
        'function e_f = LPF_Error(e, e_f_prev, tau_f, ts)'
        '% Discrete 1st-order PT1 low-pass filter on [Z, Roll, Pitch, Yaw] errors (tau_f == 0 -> pass-through).'
        'e_f = zeros(4, 1);'
        'for i = 1:4'
        '    if tau_f(i) > 0'
        '        a = tau_f(i) / (tau_f(i) + ts);'
        '        e_f(i) = a * e_f_prev(i) + (1 - a) * e(i);'
        '    else'
        '        e_f(i) = e(i);'
        '    end'
        'end'
        'end'
    }, newline), struct('e', '4', 'e_f_prev', '4', 'tau_f', '4', 'ts', '1', 'e_f', '4'));

    add_block('simulink/Signal Routing/Demux', [sub_path '/Demux_Err'], ...
        'Outputs',  '4', ...
        'Position', [405,  55, 410, 175]);

    add_block('simulink/Signal Routing/Mux', [sub_path '/Mux_U'], ...
        'Inputs',   '4', ...
        'Position', [590,  55, 595, 175]);

    add_block('simulink/Discontinuities/Saturation', [sub_path '/Sat_Actuator'], ...
        'LowerLimit', 'u_min', ...
        'UpperLimit', 'u_max', ...
        'SampleTime', 'ts', ...
        'Position',   [680, 105, 710, 135]);

    ch_sub_names = {'Fuzzy_Z', 'Fuzzy_Roll', 'Fuzzy_Pitch', 'Fuzzy_Yaw'};
    for c = 1:4
        y_top = 40 + (c - 1) * 40;
        build_fuzzy_siso_channel(sub_path, ch_sub_names{c}, ...
            sprintf('Ce(%d)', c), sprintf('Cd_gain(%d)', c), sprintf('C0(%d)', c), ...
            [455, y_top, 530, y_top + 30]);
        add_line(sub_path, sprintf('Demux_Err/%d', c), [ch_sub_names{c} '/1']);
        add_line(sub_path, [ch_sub_names{c} '/1'],     sprintf('Mux_U/%d', c));
    end

    %% 4. Wire Internal Fuzzy_PD_Controller Connections
    add_line(sub_path, 'x_ref/1',           'Outer_XY_Error/1');
    add_line(sub_path, 'y_meas/1',          'Outer_XY_Error/2');
    add_line(sub_path, 'Outer_XY_Error/1',  'LPF_XY/1');
    add_line(sub_path, 'Delay_ef_xy/1',     'LPF_XY/2');
    add_line(sub_path, 'Const_tauf_xy/1',   'LPF_XY/3');
    add_line(sub_path, 'Const_ts/1',        'LPF_XY/4');
    add_line(sub_path, 'LPF_XY/1',          'Delay_ef_xy/1');
    add_line(sub_path, 'LPF_XY/1',          'Demux_XY/1');
    add_line(sub_path, 'Demux_XY/1',        'Fuzzy_X/1');
    add_line(sub_path, 'Demux_XY/2',        'Fuzzy_Y/1');

    add_line(sub_path, 'x_ref/1',           'Select_Inner_Ref/1');
    add_line(sub_path, 'Fuzzy_X/1',         'Select_Inner_Ref/2');
    add_line(sub_path, 'Fuzzy_Y/1',         'Select_Inner_Ref/3');
    add_line(sub_path, 'Const_UseXY/1',     'Select_Inner_Ref/4');

    add_line(sub_path, 'y_meas/1',          'Selector_ZAtt/1');
    add_line(sub_path, 'Select_Inner_Ref/1','Sum_Error/1');
    add_line(sub_path, 'Selector_ZAtt/1',   'Sum_Error/2');
    add_line(sub_path, 'Sum_Error/1',       'LPF_Error/1');
    add_line(sub_path, 'Delay_ef/1',        'LPF_Error/2');
    add_line(sub_path, 'Const_tauf/1',      'LPF_Error/3');
    add_line(sub_path, 'Const_ts/1',        'LPF_Error/4');
    add_line(sub_path, 'LPF_Error/1',       'Delay_ef/1');
    add_line(sub_path, 'LPF_Error/1',       'Demux_Err/1');

    add_line(sub_path, 'Mux_U/1',           'Sat_Actuator/1');
    add_line(sub_path, 'Mux_U/1',           'u_raw/1');
    add_line(sub_path, 'Sat_Actuator/1',    'u_sat/1');

    %% 5. Wire Top-Level Connections
    add_line(mdl_name, 'ZOH_True/1',             'Mission_Manager/1');
    add_line(mdl_name, 'Ref_Traj/1',             'Mission_Manager/2');
    add_line(mdl_name, 'Mission_Manager/1',      'Fuzzy_PD_Controller/2');
    add_line(mdl_name, 'Mission_Manager/1',      'Log_xref/1');
    add_line(mdl_name, 'Mission_Manager/2',      'Stop_Mission/1');

    add_line(mdl_name, 'Fuzzy_PD_Controller/1',  'Sum_PlantIn/1');
    add_line(mdl_name, 'Fuzzy_PD_Controller/1',  'Log_usat/1');
    add_line(mdl_name, 'Fuzzy_PD_Controller/2',  'Log_uraw/1');

    add_line(mdl_name, 'Step_Dist/1',            'Sum_PlantIn/2');
    add_line(mdl_name, 'Sum_PlantIn/1',          'Tricopter_6DOF_Plant/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'Sum_Noise/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'Log_xtrue/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'ZOH_True/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/2', 'Log_wrotors/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/3', 'Log_alpha/1');
    add_line(mdl_name, 'Sensor_Noise/1',         'Sum_Noise/2');
    add_line(mdl_name, 'Sum_Noise/1',            'ZOH_Meas/1');
    add_line(mdl_name, 'ZOH_Meas/1',             'Fuzzy_PD_Controller/1');
    add_line(mdl_name, 'ZOH_Meas/1',             'Log_ymeas/1');

    %% 6. Auto-Arrange Diagrams & Save
    Simulink.BlockDiagram.arrangeSystem(sub_path);
    Simulink.BlockDiagram.arrangeSystem(mdl_name);

    save_system(mdl_name, model_path);
    close_system(mdl_name, 0);

    fprintf('Successfully built 6-DOF Fuzzy PD Simulink model: %s\n', model_path);
end

function build_fuzzy_siso_channel(parent_sub, ch_name, gain_ce_expr, gain_cd_expr, gain_c0_expr, pos_rect)
    fuz_src = ['fuzblock/Fuzzy Logic ' newline 'Controller'];
    ch_path = [parent_sub '/' ch_name];
    add_block('simulink/Ports & Subsystems/Subsystem', ch_path, 'Position', pos_rect);
    Simulink.SubSystem.deleteContents(ch_path);

    add_block('simulink/Sources/In1',  [ch_path '/e'], 'Port', '1', 'Position', [20, 60, 50, 74]);
    add_block('simulink/Sinks/Out1',   [ch_path '/u'], 'Port', '1', 'Position', [440, 88, 470, 102]);

    add_block('simulink/Math Operations/Gain', [ch_path '/Gain_Ce'], ...
        'Gain', gain_ce_expr, 'SampleTime', 'ts', 'Position', [95, 35, 135, 65]);
    add_block('simulink/Discontinuities/Saturation', [ch_path '/Sat_e'], ...
        'LowerLimit', '-1', 'UpperLimit', '1', 'SampleTime', 'ts', 'Position', [170, 35, 200, 65]);

    add_block('simulink/Discrete/Discrete Derivative', [ch_path '/Deriv_e'], ...
        'gainval', '1.0', 'ICPrevScaledInput', '0.0', 'Position', [95, 110, 135, 140]);
    add_block('simulink/Math Operations/Gain', [ch_path '/Gain_Cd'], ...
        'Gain', gain_cd_expr, 'SampleTime', 'ts', 'Position', [170, 110, 210, 140]);
    add_block('simulink/Discontinuities/Saturation', [ch_path '/Sat_de'], ...
        'LowerLimit', '-1', 'UpperLimit', '1', 'SampleTime', 'ts', 'Position', [235, 110, 265, 140]);

    add_block('simulink/Signal Routing/Mux', [ch_path '/Mux_in'], ...
        'Inputs', '2', 'Position', [290, 45, 295, 145]);
    add_block(fuz_src, [ch_path '/FIS'], ...
        'FIS', '''tricopter_sugeno_49.fis''', 'Position', [320, 72, 370, 118]);
    add_block('simulink/Math Operations/Gain', [ch_path '/Gain_C0'], ...
        'Gain', gain_c0_expr, 'SampleTime', 'ts', 'Position', [390, 80, 425, 110]);

    add_line(ch_path, 'e/1',        'Gain_Ce/1');
    add_line(ch_path, 'Gain_Ce/1',  'Sat_e/1');
    add_line(ch_path, 'Sat_e/1',    'Mux_in/1');
    add_line(ch_path, 'e/1',        'Deriv_e/1');
    add_line(ch_path, 'Deriv_e/1',  'Gain_Cd/1');
    add_line(ch_path, 'Gain_Cd/1',  'Sat_de/1');
    add_line(ch_path, 'Sat_de/1',   'Mux_in/2');
    add_line(ch_path, 'Mux_in/1',   'FIS/1');
    add_line(ch_path, 'FIS/1',      'Gain_C0/1');
    add_line(ch_path, 'Gain_C0/1',  'u/1');

    Simulink.BlockDiagram.arrangeSystem(ch_path);
end

function set_emchart_script(blk_path, script_str, port_sizes)
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_path);
    if isempty(ch)
        error('Could not locate Stateflow.EMChart at %s', blk_path);
    end
    ch.Script = script_str;
    if nargin >= 3 && ~isempty(port_sizes)
        ds = ch.find('-isa', 'Stateflow.Data');
        for i = 1:numel(ds)
            if isfield(port_sizes, ds(i).Name)
                ds(i).Props.Array.Size = port_sizes.(ds(i).Name);
            end
        end
    end
end
