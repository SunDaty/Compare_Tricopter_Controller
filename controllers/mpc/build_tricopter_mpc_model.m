function model_path = build_tricopter_mpc_model()
% BUILD_TRICOPTER_MPC_MODEL Programmatically construct models/Tricopter_MPC.slx (R2026b).
%
% Architecture (ert.tlc / ARM Cortex-M ready):
%   - From Workspace reference (`ref_traj`) + closed-loop Mission_Manager (auto Stop Simulation)
%   - Atomic Discrete Subsystem MPC_Controller:
%       * 16-state Disturbance-Augmented Kalman Predictor (ts = 0.01 s, driven by u_sat)
%         with Yaw thrust-tilt compensation (Kalman_Step_16)
%       * Offset-free Yaw-frame Rz(psi)^T rotation & steady-state target calculator
%       * Closed-loop paradigm Constrained Linear MPC QP (T_mpc = 0.02 s, Np = 35, 6 move blocks = 0.32 s)
%         solved via warm-started mpcActiveSetSolver (hard u, soft du, |phi|,|theta| <= 20 deg, |r| <= 3.2 rad/s)
%   - Shared 16-state 6-DOF Nonlinear Newton-Euler + Y-Frame Mixer + BLDC/Servo Lag Plant
%   - Independent 12-channel Band-Limited White Noise + Zero-Order Hold sampling

    proj_root  = setup_project();
    models_dir = fullfile(proj_root, 'models');
    if ~isfolder(models_dir)
        mkdir(models_dir);
    end
    addpath(models_dir);

    mdl_name   = 'Tricopter_MPC';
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

    sub_path = [mdl_name '/MPC_Controller'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub_path, ...
        'TreatAsAtomicUnit', 'on', ...
        'Position',          [285, 85, 425, 205]);
    Simulink.SubSystem.deleteContents(sub_path);

    add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_Meas'], ...
        'SampleTime', 'ts', ...
        'Position',   [195, 285, 230, 315]);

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

    % Shared 6-DOF Nonlinear + Mixer + Actuator Lag Plant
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
        'Log_xhat',    'x_hat',        [490, 140, 560, 165]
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

    %% 3. Build Atomic Subsystem MPC_Controller
    add_block('simulink/Sources/In1',  [sub_path '/y_meas'], 'Port', '1', 'Position', [30, 420, 60, 434]);
    add_block('simulink/Sources/In1',  [sub_path '/x_ref'],  'Port', '2', 'Position', [30,  90, 60, 104]);

    add_block('simulink/Sinks/Out1',   [sub_path '/u_sat'],  'Port', '1', 'Position', [820,  95, 850, 109]);
    add_block('simulink/Sinks/Out1',   [sub_path '/x_hat'],  'Port', '2', 'Position', [820, 400, 850, 414]);
    add_block('simulink/Sinks/Out1',   [sub_path '/u_raw'],  'Port', '3', 'Position', [820, 155, 850, 169]);

    % --- 3a. 16-State Disturbance-Augmented Kalman Predictor (ts = 0.01 s) ---
    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_zhat'], ...
        'InitialCondition', 'zeros(16,1)', ...
        'SampleTime',       'ts', ...
        'Position',         [450, 415, 485, 450]);

    add_block('simulink/Signal Routing/Selector', [sub_path '/Selector_xhat'], ...
        'NumberOfDimensions', '1', ...
        'IndexMode',          'One-based', ...
        'IndexOptions',       'Index vector (dialog)', ...
        'Indices',            '1:12', ...
        'InputPortWidth',     '16', ...
        'Position',           [600, 385, 640, 425]);

    obs_consts = {
        'Const_Akal',  'A_kal_obs',  [120, 470, 190, 490]
        'Const_Bobs',  'B_obs',      [120, 500, 190, 520]
        'Const_Lobs',  'L_pred_obs', [120, 530, 190, 550]
        'Const_KComp', 'p_kcomp',    [120, 560, 190, 580]
    };
    for i = 1:size(obs_consts, 1)
        add_block('simulink/Sources/Constant', [sub_path '/' obs_consts{i, 1}], ...
            'Value',      obs_consts{i, 2}, ...
            'SampleTime', 'ts', ...
            'Position',   obs_consts{i, 3});
    end

    kal_blk = [sub_path '/Kalman_Step_16'];
    add_block('simulink/User-Defined Functions/MATLAB Function', kal_blk, ...
        'Position', [260, 390, 395, 560]);
    set_emchart_script(kal_blk, strjoin({
        'function z_next = Kalman_Step_16(z_hat, u_sat, y_meas, A_kal_obs, B_obs, L_pred_obs, p_kcomp)'
        '% 16-state discrete disturbance-augmented Kalman predictor with Yaw thrust-tilt compensation.'
        'z_lin = A_kal_obs * z_hat + B_obs * u_sat + L_pred_obs * y_meas;'
        'g_v  = p_kcomp(1);'
        'Ft   = p_kcomp(2);'
        'm_v  = p_kcomp(3);'
        'ts_v = p_kcomp(4);'
        'psi  = z_hat(6); cp = cos(psi); sp = sin(psi);'
        'g_eff  = max(0.2 * g_v, g_v + u_sat(1) / m_v);'
        'Ft_eff = Ft * (g_eff / g_v);'
        'ax_lin = g_v * z_hat(5);'
        'ay_lin = -g_v * z_hat(4) + (Ft / m_v) * u_sat(4);'
        'ax_b   = g_eff * z_hat(5);'
        'ay_b   = -g_eff * z_hat(4) + (Ft_eff / m_v) * u_sat(4);'
        'dax = (cp * ax_b - sp * ay_b) - ax_lin;'
        'day = (sp * ax_b + cp * ay_b) - ay_lin;'
        'z_next = z_lin;'
        'z_next(1) = z_next(1) + 0.5 * ts_v * ts_v * dax;'
        'z_next(2) = z_next(2) + 0.5 * ts_v * ts_v * day;'
        'z_next(7) = z_next(7) + ts_v * dax;'
        'z_next(8) = z_next(8) + ts_v * day;'
        'end'
    }, newline), struct( ...
        'z_hat', '16', 'u_sat', '4', 'y_meas', '12', ...
        'A_kal_obs', '[16 16]', 'B_obs', '[16 4]', 'L_pred_obs', '[16 12]', ...
        'p_kcomp', '4', 'z_next', '16'), struct('z_hat', 'double', 'z_next', 'double'));

    % --- 3b. Constrained Linear MPC QP Step (T_mpc = 0.02 s, 50 Hz) ---
    add_block('simulink/Discrete/Zero-Order Hold', [sub_path '/ZOH_zhat_m'], ...
        'SampleTime', 'T_mpc', ...
        'Position',   [160, 50, 195, 75]);
    add_block('simulink/Discrete/Zero-Order Hold', [sub_path '/ZOH_xref_m'], ...
        'SampleTime', 'T_mpc', ...
        'Position',   [160, 85, 195, 110]);

    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_uprev'], ...
        'InitialCondition', 'zeros(4,1)', ...
        'SampleTime',       'T_mpc', ...
        'Position',         [600, 215, 635, 245]);

    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_iA'], ...
        'InitialCondition', 'false(143,1)', ...
        'SampleTime',       'T_mpc', ...
        'Position',         [600, 260, 635, 290]);

    mpc_consts = {
        'Const_Kinf',    'K_inf',    [120, 125, 195, 143]
        'Const_Linv',    'Linv',     [120, 148, 195, 166]
        'Const_fqp',     'f_qp',     [120, 171, 195, 189]
        'Const_Aineq',   'A_ineq',   [120, 194, 195, 212]
        'Const_bconst',  'b_const',  [120, 217, 195, 235]
        'Const_Bdx',     'B_dx',     [120, 240, 195, 258]
        'Const_Buss',    'B_uss',    [120, 263, 195, 281]
        'Const_Buprev',  'B_uprev',  [120, 286, 195, 304]
        'Const_Battss',  'B_attss',  [120, 309, 195, 327]
        'Const_umin',    'u_min',    [120, 332, 195, 350]
        'Const_umax',    'u_max',    [120, 355, 195, 373]
        'Const_mpceq',   'p_mpc_eq', [120, 378, 195, 396]
    };
    for i = 1:size(mpc_consts, 1)
        add_block('simulink/Sources/Constant', [sub_path '/' mpc_consts{i, 1}], ...
            'Value',      mpc_consts{i, 2}, ...
            'SampleTime', 'T_mpc', ...
            'Position',   mpc_consts{i, 3});
    end

    qp_blk = [sub_path '/MPC_QP_Step'];
    add_block('simulink/User-Defined Functions/MATLAB Function', qp_blk, ...
        'Position', [300, 45, 510, 345]);
    set_emchart_script(qp_blk, strjoin({
        'function [u_sat, u_raw, iA_out] = MPC_QP_Step(z_hat, x_ref, u_prev, iA_prev, ...'
        '    K_inf, Linv, f_qp, A_ineq, b_const, B_dx, B_uss, B_uprev, B_attss, u_min, u_max, p_mpc_eq)'
        '% Closed-loop paradigm offset-free constrained Linear MPC (mpcActiveSetSolver, ert.tlc ready).'
        'x_hat = z_hat(1:12);'
        'd_hat = z_hat(13:16);'
        'm_v   = p_mpc_eq(1);'
        'g_v   = p_mpc_eq(2);'
        'Ft_v  = p_mpc_eq(3);'
        'b_yaw = p_mpc_eq(4);'
        ''
        '% 1. Rotate Earth horizontal state, reference, and disturbance into body heading frame'
        'psi = x_hat(6); cp = cos(psi); sp = sin(psi);'
        'x_b = x_hat;'
        'x_b(1) =  cp * x_hat(1) + sp * x_hat(2);'
        'x_b(2) = -sp * x_hat(1) + cp * x_hat(2);'
        'x_b(7) =  cp * x_hat(7) + sp * x_hat(8);'
        'x_b(8) = -sp * x_hat(7) + cp * x_hat(8);'
        'rx_b   =  cp * x_ref(1) + sp * x_ref(2);'
        'ry_b   = -sp * x_ref(1) + cp * x_ref(2);'
        'dx_d   =  cp * d_hat(1) + sp * d_hat(2);'
        'dy_d   = -sp * d_hat(1) + cp * d_hat(2);'
        ''
        '% 2. Closed-form offset-free equilibrium target (x_ss, u_ss)'
        'u_ss    = zeros(4, 1);'
        'u_ss(1) = -m_v * d_hat(3);'
        'u_ss(4) = -d_hat(4) / b_yaw;'
        'u_ss    = max(u_min, min(u_max, u_ss));'
        'theta_ss = max(-0.25, min(0.25, -dx_d / g_v));'
        'phi_ss   = max(-0.25, min(0.25, (dy_d + (Ft_v / m_v) * u_ss(4)) / g_v));'
        'x_ss     = [rx_b; ry_b; x_ref(3); phi_ss; theta_ss; x_ref(4); 0; 0; 0; 0; 0; 0];'
        ''
        '% 3. Tracking deviation & unconstrained infinite-horizon command'
        'dx0   = x_b - x_ss;'
        'u_raw = u_ss - K_inf * dx0;'
        ''
        '% 4. Assemble RHS b_ineq and solve dense QP only if any constraint is active'
        'b_ineq = b_const + B_dx * dx0 + B_uss * u_ss + B_uprev * u_prev + B_attss * [phi_ss; theta_ss];'
        'if all(b_ineq >= 0.0)'
        '    u_opt  = u_raw;'
        '    iA_out = false(143, 1);'
        'else'
        '    opts = mpcActiveSetOptions;'
        '    opts.UseHessianAsInput = false;'
        '    opts.IntegrityChecks   = false;'
        '    opts.MaxIterations     = 120;'
        '    [z_opt, exitflag, iA_sol] = mpcActiveSetSolver(Linv, f_qp, A_ineq, b_ineq, ...'
        '        zeros(0, 27), zeros(0, 1), logical(iA_prev), opts);'
        '    if exitflag >= 0'
        '        u_opt  = u_raw + z_opt(1:4);'
        '        iA_out = logical(iA_sol);'
        '    else'
        '        u_opt  = u_raw;'
        '        iA_out = false(143, 1);'
        '    end'
        'end'
        'u_sat = max(u_min, min(u_max, u_opt));'
        'end'
    }, newline), struct( ...
        'z_hat', '16', 'x_ref', '4', 'u_prev', '4', 'iA_prev', '143', ...
        'K_inf', '[4 12]', 'Linv', '[27 27]', 'f_qp', '27', 'A_ineq', '[143 27]', ...
        'b_const', '143', 'B_dx', '[143 12]', 'B_uss', '[143 4]', 'B_uprev', '[143 4]', ...
        'B_attss', '[143 2]', 'u_min', '4', 'u_max', '4', 'p_mpc_eq', '4', ...
        'u_sat', '4', 'u_raw', '4', 'iA_out', '143'), struct( ...
        'iA_prev', 'boolean', 'iA_out', 'boolean', 'u_sat', 'double', 'u_raw', 'double'));

    % Explicit ZOH upsampling T_mpc -> ts for clean single-tasking rate alignment
    add_block('simulink/Signal Attributes/Rate Transition', [sub_path '/RT_usat'], ...
        'Integrity',       'off', ...
        'Deterministic',   'off', ...
        'OutPortSampleTime', 'ts', ...
        'Position',        [695, 85, 730, 115]);
    add_block('simulink/Signal Attributes/Rate Transition', [sub_path '/RT_uraw'], ...
        'Integrity',       'off', ...
        'Deterministic',   'off', ...
        'OutPortSampleTime', 'ts', ...
        'Position',        [695, 145, 730, 175]);

    %% 4. Wire Internal MPC_Controller Connections
    add_line(sub_path, 'Delay_zhat/1',     'Kalman_Step_16/1');
    add_line(sub_path, 'RT_usat/1',        'Kalman_Step_16/2');
    add_line(sub_path, 'y_meas/1',         'Kalman_Step_16/3');
    add_line(sub_path, 'Const_Akal/1',     'Kalman_Step_16/4');
    add_line(sub_path, 'Const_Bobs/1',     'Kalman_Step_16/5');
    add_line(sub_path, 'Const_Lobs/1',     'Kalman_Step_16/6');
    add_line(sub_path, 'Const_KComp/1',    'Kalman_Step_16/7');
    add_line(sub_path, 'Kalman_Step_16/1', 'Delay_zhat/1');

    add_line(sub_path, 'Delay_zhat/1',     'Selector_xhat/1');
    add_line(sub_path, 'Selector_xhat/1',  'x_hat/1');

    add_line(sub_path, 'Delay_zhat/1',     'ZOH_zhat_m/1');
    add_line(sub_path, 'x_ref/1',          'ZOH_xref_m/1');
    add_line(sub_path, 'ZOH_zhat_m/1',     'MPC_QP_Step/1');
    add_line(sub_path, 'ZOH_xref_m/1',     'MPC_QP_Step/2');
    add_line(sub_path, 'Delay_uprev/1',    'MPC_QP_Step/3');
    add_line(sub_path, 'Delay_iA/1',       'MPC_QP_Step/4');
    for i = 1:size(mpc_consts, 1)
        add_line(sub_path, [mpc_consts{i, 1} '/1'], sprintf('MPC_QP_Step/%d', 4 + i));
    end

    add_line(sub_path, 'MPC_QP_Step/1',    'Delay_uprev/1');
    add_line(sub_path, 'MPC_QP_Step/1',    'RT_usat/1');
    add_line(sub_path, 'MPC_QP_Step/2',    'RT_uraw/1');
    add_line(sub_path, 'MPC_QP_Step/3',    'Delay_iA/1');
    add_line(sub_path, 'RT_usat/1',        'u_sat/1');
    add_line(sub_path, 'RT_uraw/1',        'u_raw/1');

    %% 5. Wire Top-Level Connections
    add_line(mdl_name, 'ZOH_True/1',             'Mission_Manager/1');
    add_line(mdl_name, 'Ref_Traj/1',             'Mission_Manager/2');
    add_line(mdl_name, 'Mission_Manager/1',      'MPC_Controller/2');
    add_line(mdl_name, 'Mission_Manager/1',      'Log_xref/1');
    add_line(mdl_name, 'Mission_Manager/2',      'Stop_Mission/1');

    add_line(mdl_name, 'MPC_Controller/1',       'Sum_PlantIn/1');
    add_line(mdl_name, 'MPC_Controller/1',       'Log_usat/1');
    add_line(mdl_name, 'MPC_Controller/2',       'Log_xhat/1');
    add_line(mdl_name, 'MPC_Controller/3',       'Log_uraw/1');

    add_line(mdl_name, 'Step_Dist/1',            'Sum_PlantIn/2');
    add_line(mdl_name, 'Sum_PlantIn/1',          'Tricopter_6DOF_Plant/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'Sum_Noise/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'Log_xtrue/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/1', 'ZOH_True/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/2', 'Log_wrotors/1');
    add_line(mdl_name, 'Tricopter_6DOF_Plant/3', 'Log_alpha/1');
    add_line(mdl_name, 'Sensor_Noise/1',         'Sum_Noise/2');
    add_line(mdl_name, 'Sum_Noise/1',            'ZOH_Meas/1');
    add_line(mdl_name, 'ZOH_Meas/1',             'MPC_Controller/1');

    %% 6. Auto-Arrange Diagrams & Save
    Simulink.BlockDiagram.arrangeSystem(sub_path);
    Simulink.BlockDiagram.arrangeSystem(mdl_name);

    save_system(mdl_name, model_path);
    close_system(mdl_name, 0);

    fprintf('Successfully built 6-DOF MPC Simulink model: %s\n', model_path);
end

function set_emchart_script(blk_path, script_str, port_sizes, port_types)
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_path);
    if isempty(ch)
        error('Could not locate Stateflow.EMChart at %s', blk_path);
    end
    ch.Script = script_str;
    ds = ch.find('-isa', 'Stateflow.Data');
    for i = 1:numel(ds)
        if nargin >= 3 && ~isempty(port_sizes) && isfield(port_sizes, ds(i).Name)
            ds(i).Props.Array.Size = port_sizes.(ds(i).Name);
        end
        if nargin >= 4 && ~isempty(port_types) && isfield(port_types, ds(i).Name)
            ds(i).DataType = port_types.(ds(i).Name);
        end
    end
end
