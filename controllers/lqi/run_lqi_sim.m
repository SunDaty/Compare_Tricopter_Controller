function [sim_data, metrics, ctrl] = run_lqi_sim(scenario, show_plots, plot_opts, aw_enable)
% RUN_LQI_SIM Run Tricopter LQI closed-loop Simulink verification for a named scenario or round-trip task.
%
% Usage:
%   [sim_data, metrics, ctrl] = run_lqi_sim('setpoint', true, struct('target', [1.5;1.5;1.5;0]));
%   [sim_data, metrics, ctrl] = run_lqi_sim('circle', true, struct('z_alt', 2.0, 'radius', 1.5));
%
% Tasks & Scenarios:
%   'setpoint'    : Task 1 — Round-trip to fixed 3D setpoint & return to [0,0,0] (auto-stop)
%   'circle'      : Task 2 — Climb to z_alt -> 360 deg circle -> return & land [0,0,0] (auto-stop)
%   'thesis'      : Step r = [1, 1, 1, 0.5] at t = 1.0 s + 12-ch noise (Report Figs. 5.10-5.12)
%   'nominal'     : Step r = [1, 1, 1, 1] at t = 0.5 s, no noise, no disturbance
%   'noisy'       : Step r = [1, 1, 1, 0.5] at t = 0.5 s with 12-ch sensor noise
%   'disturbance' : Step r = [1, 1, 1, 0.5] + step dist [-2.94N, 0, 0, -0.0414rad] at t = 5 s
%   'saturation'  : Large step r = [0, 0, 15, 5] over 15 s to exercise actuator saturation + AW
%   'yaw90'       : 3D flight with 90 deg yaw rotation r = [1, 1, 1, pi/2] over 12 s

    if nargin < 1 || isempty(scenario)
        scenario = 'nominal';
    end
    if nargin < 2 || isempty(show_plots)
        show_plots = true;
    end
    if nargin < 3 || isempty(plot_opts)
        plot_opts = struct();
    end
    if nargin < 4 || isempty(aw_enable)
        aw_enable = true;
    end

    setup_project();

    p     = tricopter_params();
    plant = tricopter_linear_model(p);
    ctrl  = design_lqi(plant, p);

    if ~exist('Tricopter_LQI', 'file')
        build_tricopter_lqi_model();
    end

    %% Configure Scenario / Closed-Loop Mission Parameters
    t_step       = 0.5;
    t_dist       = 5.0;
    x0           = zeros(12, 1);
    T_sim        = p.T_sim;
    noise_enable = 0;
    d_ext        = zeros(4, 1);
    mission_cfg  = zeros(10, 1);
    is_mission   = false;

    switch lower(string(scenario))
        case "setpoint"
            is_mission   = false;
            T_sim        = get_opt(plot_opts, 'T_sim',        10.0);
            t_step       = get_opt(plot_opts, 't_step',       1.0);
            noise_enable = get_opt(plot_opts, 'noise_enable', 0);
            target       = get_opt(plot_opts, 'target',       [1.0; 1.0; 1.0; 0.5]);
            mission_cfg  = zeros(10, 1);
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', target(:)));
            traj_info.task_type = 'setpoint';
            traj_info.target    = target(:);
            traj_info.label     = sprintf('Task 1 Step Hover [%.2g, %.2g, %.2g, %.2g] at t=%.1fs', target, t_step);
            title_tag    = traj_info.label;

        case "circle"
            is_mission   = true;
            T_sim        = get_opt(plot_opts, 'T_sim',        45.0);
            noise_enable = get_opt(plot_opts, 'noise_enable', 0);
            z_alt        = get_opt(plot_opts, 'z_alt',        2.0);
            radius       = get_opt(plot_opts, 'radius',       1.5);
            period       = get_opt(plot_opts, 'period',       10.0);
            tol_pos      = get_opt(plot_opts, 'tol_pos',      0.12);
            tol_vel      = get_opt(plot_opts, 'tol_vel',      0.25);
            dwell_req    = get_opt(plot_opts, 'dwell_req',    0.25);
            t_delay      = get_opt(plot_opts, 't_delay',      0.20);
            mission_cfg  = [2; radius; z_alt; period; 0; tol_pos; tol_vel; dwell_req; p.ts; t_delay];
            ref_traj     = timeseries(zeros(2, 4), [0; T_sim], 'Name', 'ref_traj');
            traj_info    = struct('task_type', 'circle', 'T_sim', T_sim, 'eval_start_t', 0.0, ...
                                  'z_alt', z_alt, 'radius', radius, 'period', period, ...
                                  'label', sprintf('Task 2 Round-Trip Circle (Z=%.2f m, R=%.2f m, T=%.1f s)', z_alt, radius, period));
            t_step       = 0.0;
            title_tag    = traj_info.label;

        case "thesis"
            t_step       = 1.0;
            noise_enable = 1;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 1; 1; 0.5]));
            title_tag    = 'Thesis Noisy [1, 1, 1, 0.5] at t=1.0s';

        case "nominal"
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 1; 1; 1]));
            title_tag    = 'Nominal Step [1, 1, 1, 1]';

        case "noisy"
            noise_enable = 1;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 1; 1; 0.5]));
            title_tag    = '12-Ch Sensor Noise [1, 1, 1, 0.5]';

        case "disturbance"
            d_ext        = [-2.94; 0; 0; -0.0414];
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 1; 1; 0.5]));
            title_tag    = 'Disturbance (+20% Mass & Tail Trim at t=5s)';

        case "saturation"
            T_sim        = 15.0;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [0; 0; 15; 5]));
            title_tag    = 'Saturation & Back-Calc AW [0, 0, 15, 5]';

        case "yaw90"
            T_sim        = 12.0;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 1; 1; pi/2]));
            title_tag    = '6-DOF Yaw=90 deg Rotation [1, 1, 1, pi/2]';

        otherwise
            error('Unknown scenario "%s".', scenario);
    end

    if noise_enable
        noise_cov = (p.sig_meas.^2) * p.ts;
    else
        noise_cov = zeros(1, 12);
    end

    if aw_enable
        K_aw_use = ctrl.K_aw;
        aw_tag   = '';
    else
        K_aw_use = zeros(4, 4);
        aw_tag   = ' [AW OFF]';
    end

    %% Populate SimulationInput Without Polluting Base Workspace
    ensure_fresh_models('Tricopter_LQI');
    simIn = Simulink.SimulationInput('Tricopter_LQI');
    vars = struct( ...
        'A',           plant.A, ...
        'B',           plant.B, ...
        'C',           plant.C, ...
        'D',           plant.D, ...
        'Ad',          plant.Ad, ...
        'Bd',          plant.Bd, ...
        'Cd',          plant.Cd, ...
        'Dd',          plant.Dd, ...
        'K_x',         ctrl.K_x, ...
        'K_i',         ctrl.K_i, ...
        'K_aw',        K_aw_use, ...
        'A_kalman',    ctrl.A_kalman, ...
        'L_pred',      ctrl.L_pred, ...
        'u_min',       p.u_min, ...
        'u_max',       p.u_max, ...
        'ts',          p.ts, ...
        'T_sim',       T_sim, ...
        'ref_traj',    ref_traj, ...
        'mission_cfg', mission_cfg, ...
        't_dist',      t_dist, ...
        'd_ext',       d_ext, ...
        'x0',          x0, ...
        'noise_cov',   noise_cov, ...
        'p_nl',        p.nl_vec, ...
        'w_hover',     p.w_hover, ...
        'alpha_trim',  p.alpha_trim, ...
        'alpha_max',   p.alpha_max, ...
        'tau_motor',   p.tau_motor, ...
        'tau_servo',   p.tau_servo, ...
        'p_kcomp',     [p.g; p.F_hover_tail; p.m; p.ts]);

    var_names = fieldnames(vars);
    for i = 1:numel(var_names)
        simIn = simIn.setVariable(var_names{i}, vars.(var_names{i}));
    end

    %% Run Simulink Simulation
    out = sim(simIn);

    t            = out.x_true.Time(:);
    n_t          = numel(t);
    x_ref        = normalize_ts(out.x_ref,        n_t);
    x_true       = normalize_ts(out.x_true,       n_t);
    x_hat        = normalize_ts(out.x_hat,        n_t);
    u_sat        = normalize_ts(out.u_sat,        n_t);
    u_raw        = normalize_ts(out.u_raw,        n_t);
    w_rotors     = normalize_ts(out.w_rotors,     n_t);
    alpha_actual = normalize_ts(out.alpha_actual, n_t);
    alpha_actual = alpha_actual(:);

    t_complete        = t(end);
    mission_completed = ~is_mission || (t_complete < T_sim - 2 * p.ts);

    sim_data.controller        = 'LQI';
    sim_data.scenario          = char(scenario);
    sim_data.task_type         = traj_info.task_type;
    sim_data.traj_info         = traj_info;
    sim_data.aw_enable         = aw_enable;
    sim_data.t                 = t;
    sim_data.t_complete        = t_complete;
    sim_data.mission_completed = mission_completed;
    sim_data.t_step            = t_step;
    sim_data.t_dist            = t_dist;
    sim_data.x_ref             = x_ref;
    sim_data.x_true            = x_true;
    sim_data.x_hat             = x_hat;
    sim_data.has_kalman        = true;
    sim_data.u_sat             = u_sat;
    sim_data.u_raw             = u_raw;
    sim_data.w_rotors          = w_rotors;
    sim_data.alpha_actual      = alpha_actual;
    sim_data.track_idx         = [1, 2, 3, 6];
    sim_data.track_names       = {'X (m)', 'Y (m)', 'Z (m)', 'Yaw \psi'};
    sim_data.sat_diff          = max(abs(u_raw - u_sat), [], 'all');

    %% Evaluate & Print Metrics + Completion + Energy
    y_track = x_true(:, [1 2 3 6]);
    metrics = evaluate_metrics(t, y_track, x_ref, u_sat, x_true, t_step, ...
        ['LQI 6-DOF Verification: ' title_tag aw_tag], {'X (m)', 'Y (m)', 'Z (m)', 'Yaw (rad)'}, traj_info);

    fprintf('Stability Margins: ||S_in||_inf = %.2f dB, ||T_in||_inf = %.2f dB\n', ...
        ctrl.margins.S_inf_dB, ctrl.margins.T_inf_dB);
    for ch = 1:4
        m_ch = ctrl.margins.channels(ch);
        fprintf('  %-18s: GM_up = %5.1f dB, PM = %5.1f deg (@ %4.1f rad/s), DelayMargin = %5.1f ms\n', ...
            m_ch.name, m_ch.GM_up_dB, m_ch.PM_deg, m_ch.Wcp_rad_s, m_ch.DelayMargin_ms);
    end
    rpm = w_rotors * 60 / (2 * pi);
    fprintf('Physical Actuators: Rotors [%.0f, %.0f] RPM, Tail |alpha_actual|_max = %.2f deg, Max |u_raw - u_sat| = %.4f\n', ...
        min(rpm, [], 'all'), max(rpm, [], 'all'), rad2deg(max(abs(alpha_actual))), sim_data.sat_diff);

    energy                    = compute_energy(sim_data, p);
    sim_data.energy           = energy;
    metrics.energy            = energy;
    metrics.t_complete        = t_complete;
    metrics.mission_completed = mission_completed;

    done_str = 'YES'; if ~mission_completed, done_str = 'NO (TIMEOUT)'; end
    fprintf('Mission & Energy  : Done = %s, Completion Time = %.2f s, E_elec = %.1f J (%.2f mAh), P_avg = %.1f W (Peak %.1f W)\n', ...
        done_str, t_complete, energy.E_elec_J, energy.E_elec_mAh, energy.P_avg_W, energy.P_peak_W);

    %% Plot Results & Optional 3D Visualization
    if show_plots
        plot_tricopter_results(sim_data, p, ['LQI (' char(scenario) aw_tag ')'], plot_opts);
        drawnow;
    end
    if isfield(plot_opts, 'show_3d') && plot_opts.show_3d
        animate_tricopter_3d(sim_data, p, struct('start_delay', get_opt(plot_opts, 'start_delay', 2.0)));
    end
end

function M = normalize_ts(ts_obj, n_t)
    M = squeeze(ts_obj.Data);
    if size(M, 1) ~= n_t && size(M, 2) == n_t
        M = M.';
    end
end

function val = get_opt(s, name, default_val)
    if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
        val = s.(name);
    else
        val = default_val;
    end
end
