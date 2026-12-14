function [sim_data, metrics, ctrl] = run_fuzzy_sim(scenario, show_plots, plot_opts, varargin)
% RUN_FUZZY_SIM Run Tricopter 49-rule Sugeno Fuzzy PD (+ optional PT1 LPF) verification.
%
% Usage:
%   [sim_data, metrics, ctrl] = run_fuzzy_sim('setpoint', true, struct('target', [1.5;1.5;1.5;0]));
%   [sim_data, metrics, ctrl] = run_fuzzy_sim('circle', true, struct('z_alt', 2.0, 'radius', 1.5));
%   [sim_data, metrics, ctrl] = run_fuzzy_sim('fuzzy_pd', 'thesis_noisy', false);
%   [sim_data, metrics, ctrl] = run_fuzzy_sim('fuzzy_pd_lpf', 'thesis_noisy', false);
%
% Tasks & Scenarios:
%   'setpoint'      : Task 1 — Round-trip to fixed 3D setpoint & return to [0,0,0] (auto-stop)
%   'circle'        : Task 2 — Climb to z_alt -> 360 deg circle -> return & land [0,0,0] (auto-stop)
%   'thesis_ideal'  : Step [Z=1, Roll=0, Pitch=0, Yaw=0] at t=1.0 s, no noise (inner loop only)
%   'thesis_noisy'  : Step [Z=1, Roll=0, Pitch=0, Yaw=0] at t=1.0 s + 12-ch noise (inner loop only)
%   'nominal'       : Step [Z=1, Roll=0, Pitch=0, Yaw=0.5] at t=0.5 s, no noise
%   'noisy'         : Step [Z=1, Roll=0, Pitch=0, Yaw=0.5] at t=0.5 s + 12-ch noise
%   'disturbance'   : Step [1, 0, 0, 0.5] + dist [-2.94N, 0, 0, -0.0414rad] at t=5.0 s
%   'attitude_step' : Step [1, 0.15, -0.15, 0.5] at t=0.5 s, no noise

    % Optional leading mode argument ('fuzzy_pd' disables LPF; 'fuzzy_pd_lpf' or omitted enables LPF)
    default_lpf = true;
    if nargin >= 1 && (ischar(scenario) || isstring(scenario)) && ...
            ismember(lower(string(scenario)), ["fuzzy_pd", "fuzzy_pd_lpf"])
        default_lpf = strcmpi(string(scenario), "fuzzy_pd_lpf");
        if nargin >= 2, scenario = show_plots; else, scenario = 'thesis_ideal'; end
        if nargin >= 3, show_plots = plot_opts; else, show_plots = true; end
        if nargin >= 4, plot_opts = varargin{1}; else, plot_opts = struct(); end
    else
        if nargin < 1 || isempty(scenario), scenario = 'thesis_ideal'; end
        if nargin < 2 || isempty(show_plots), show_plots = true; end
        if nargin < 3 || isempty(plot_opts), plot_opts = struct(); end
    end

    setup_project();

    p    = tricopter_params();
    ctrl = design_fuzzy(p);

    if ~exist('Tricopter_Fuzzy_PD', 'file')
        build_tricopter_fuzzy_model();
    end

    %% Configure Scenario / Closed-Loop Mission Parameters
    t_step       = 0.5;
    t_dist       = 5.0;
    x0           = zeros(12, 1);
    T_sim        = p.T_sim;
    noise_enable = 0;
    d_ext        = zeros(4, 1);
    use_xy_outer = 0;
    mission_cfg  = zeros(10, 1);
    is_mission   = false;

    switch lower(string(scenario))
        case "setpoint"
            use_xy_outer = 1;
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
            use_xy_outer = 1;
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

        case "thesis_ideal"
            t_step = 1.0;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 0; 0; 0]));
            title_tag = 'Thesis Ideal [Z=1, Roll=0, Pitch=0, Yaw=0]';

        case "thesis_noisy"
            t_step       = 1.0;
            noise_enable = 1;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 0; 0; 0]));
            title_tag = 'Thesis 12-Ch Sensor Noise [Z=1, Roll=0, Pitch=0, Yaw=0]';

        case "nominal"
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 0; 0; 0.5]));
            title_tag = 'Nominal Step [Z=1, Roll=0, Pitch=0, Yaw=0.5]';

        case "noisy"
            noise_enable = 1;
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 0; 0; 0.5]));
            title_tag = '12-Ch Sensor Noise [Z=1, Roll=0, Pitch=0, Yaw=0.5]';

        case "disturbance"
            d_ext = [-2.94; 0; 0; -0.0414];
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 0; 0; 0.5]));
            title_tag = 'Disturbance (+20% Mass & Tail Trim at t=5s)';

        case "attitude_step"
            [ref_traj, traj_info] = generate_reference_trajectory('step', p.ts, T_sim, ...
                struct('t_step', t_step, 'r_step', [1; 0.15; -0.15; 0.5]));
            title_tag = 'Attitude Step [Z=1, Roll=0.15, Pitch=-0.15, Yaw=0.5]';

        otherwise
            error('Unknown scenario "%s".', scenario);
    end

    if noise_enable
        noise_cov = (p.sig_meas.^2) * p.ts;
    else
        noise_cov = zeros(1, 12);
    end

    use_lpf = logical(get_opt(plot_opts, 'use_lpf', default_lpf));
    if use_lpf
        tau_f    = get_opt(plot_opts, 'tau_f',    ctrl.tau_f_lpf);
        tau_f_xy = get_opt(plot_opts, 'tau_f_xy', ctrl.tau_f_xy_lpf);
        ctrl_label = 'Fuzzy PD + LPF';
        mode_str   = 'fuzzy_pd_lpf';
    else
        tau_f    = get_opt(plot_opts, 'tau_f',    ctrl.tau_f_raw);
        tau_f_xy = get_opt(plot_opts, 'tau_f_xy', ctrl.tau_f_xy_raw);
        ctrl_label = 'Fuzzy PD';
        mode_str   = 'fuzzy_pd';
    end

    %% Populate SimulationInput (Zero Linear Model Dependency!)
    ensure_fresh_models('Tricopter_Fuzzy_PD');
    simIn = Simulink.SimulationInput('Tricopter_Fuzzy_PD');
    vars = struct( ...
        'Ce',           ctrl.Ce, ...
        'Cd_gain',      ctrl.Cd, ...
        'C0',           ctrl.C0, ...
        'Ce_xy',        ctrl.Ce_xy, ...
        'Cd_xy',        ctrl.Cd_xy, ...
        'C0_xy',        ctrl.C0_xy, ...
        'tau_f',        tau_f(:), ...
        'tau_f_xy',     tau_f_xy(:), ...
        'use_xy_outer', use_xy_outer, ...
        'u_min',        p.u_min, ...
        'u_max',        p.u_max, ...
        'ts',           p.ts, ...
        'T_sim',        T_sim, ...
        'ref_traj',     ref_traj, ...
        'mission_cfg',  mission_cfg, ...
        't_dist',       t_dist, ...
        'd_ext',        d_ext, ...
        'x0',           x0, ...
        'noise_cov',    noise_cov, ...
        'p_nl',         p.nl_vec, ...
        'w_hover',      p.w_hover, ...
        'alpha_trim',   p.alpha_trim, ...
        'alpha_max',    p.alpha_max, ...
        'tau_motor',    p.tau_motor, ...
        'tau_servo',    p.tau_servo);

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
    y_meas       = normalize_ts(out.y_meas,       n_t);
    u_sat        = normalize_ts(out.u_sat,        n_t);
    u_raw        = normalize_ts(out.u_raw,        n_t);
    w_rotors     = normalize_ts(out.w_rotors,     n_t);
    alpha_actual = normalize_ts(out.alpha_actual, n_t);
    alpha_actual = alpha_actual(:);

    if use_xy_outer > 0.5
        track_idx     = [1, 2, 3, 6];
        track_names   = {'X (m)', 'Y (m)', 'Z (m)', 'Yaw \psi'};
        ch_names_eval = {'X (m)', 'Y (m)', 'Z (m)', 'Yaw (rad)'};
    else
        track_idx     = [3, 4, 5, 6];
        track_names   = {'Z (m)', 'Roll \phi', 'Pitch \theta', 'Yaw \psi'};
        ch_names_eval = {'Z (m)', 'Roll (rad)', 'Pitch (rad)', 'Yaw (rad)'};
    end

    t_complete        = t(end);
    mission_completed = ~is_mission || (t_complete < T_sim - 2 * p.ts);

    sim_data.controller        = ctrl_label;
    sim_data.mode              = mode_str;
    sim_data.use_lpf           = use_lpf;
    sim_data.tau_f             = tau_f(:);
    sim_data.tau_f_xy          = tau_f_xy(:);
    sim_data.scenario          = char(scenario);
    sim_data.task_type         = traj_info.task_type;
    sim_data.traj_info         = traj_info;
    sim_data.t                 = t;
    sim_data.t_complete        = t_complete;
    sim_data.mission_completed = mission_completed;
    sim_data.t_step            = t_step;
    sim_data.t_dist            = t_dist;
    sim_data.x_ref             = x_ref;
    sim_data.x_true            = x_true;
    sim_data.y_meas            = y_meas;
    sim_data.x_hat             = [];
    sim_data.has_kalman        = false;
    sim_data.u_sat             = u_sat;
    sim_data.u_raw             = u_raw;
    sim_data.w_rotors          = w_rotors;
    sim_data.alpha_actual      = alpha_actual;
    sim_data.track_idx         = track_idx;
    sim_data.track_names       = track_names;
    sim_data.sat_diff          = max(abs(u_raw - u_sat), [], 'all');

    %% Evaluate & Print Metrics + Completion + Energy
    y_track = x_true(:, track_idx);
    metrics = evaluate_metrics(t, y_track, x_ref, u_sat, x_true, t_step, ...
        [ctrl_label ' 6-DOF Verification: ' title_tag], ch_names_eval, traj_info);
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
        plot_tricopter_results(sim_data, p, [ctrl_label ' (' char(scenario) ')'], plot_opts);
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
