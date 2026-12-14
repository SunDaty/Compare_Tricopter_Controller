function results = compare_controllers(show_plots)
% COMPARE_CONTROLLERS Unified 4-controller benchmark across LQG, LQI, Fuzzy PD + LPF, and MPC.
%
% Suite A: Altitude (Z = 1 m) & Yaw (0.5 rad) under Ideal vs 12-Ch Sensor Noise
% Suite B: Full 4-channel step [X, Y, Z, Yaw] (LQG, LQI, MPC) under Nominal, Disturbance (+20% mass) & Yaw = 90 deg
% Suite C: Task 1 (Step Hover [1,1,1,0.5]) & Task 2 (Round-Trip Circle Z=2m, R=1.5m) — Ideal & 12-Ch White Noise

    if nargin < 1 || isempty(show_plots)
        show_plots = true;
    end

    setup_project();

    p     = tricopter_params();
    plant = tricopter_linear_model(p);

    c_lqg = design_lqg(plant, p);
    c_lqi = design_lqi(plant, p);
    c_fuz = design_fuzzy(p);
    c_mpc = design_mpc(plant, p);

    if ~exist('Tricopter_LQG', 'file'),      build_tricopter_lqg_model();   end
    if ~exist('Tricopter_LQI', 'file'),      build_tricopter_lqi_model();   end
    if ~exist('Tricopter_Fuzzy_PD', 'file'), build_tricopter_fuzzy_model(); end
    if ~exist('Tricopter_MPC', 'file'),      build_tricopter_mpc_model();   end

    t_step      = 0.5;
    t_dist      = 5.0;
    T_sim       = p.T_sim;
    x0          = zeros(12, 1);
    ctrl_names  = {'LQG', 'LQI', 'Fuzzy_PD', 'MPC'};
    disp_names  = {'LQG', 'LQI', 'Fuzzy PD + LPF', 'MPC'};
    noise_modes = {'Ideal', 'Noisy'};

    %% SUITE A: LQG vs LQI vs Fuzzy PD + LPF vs MPC (Z = 1 m, Yaw = 0.5 rad)
    suiteA = struct();
    fprintf('\n==================================================================================================================\n');
    fprintf('SUITE A: Altitude (Z = 1.0 m) & Yaw (0.5 rad) Comparison — Ideal vs 12-Ch Sensor Noise (m = %.2f kg)\n', p.m);
    fprintf('==================================================================================================================\n');
    fprintf('%-14s | %-5s | %6s | %6s | %7s | %7s | %7s | %7s | %7s | %7s | %7s | %7s\n', ...
        'Controller', 'Mode', 'Z tr', 'Z ts', 'Z POT%', 'Z ess', 'Z std', ...
        'Psi ts', 'Psi ess', '|dT|mx', '|Mx|mx', '|a|max');
    fprintf('------------------------------------------------------------------------------------------------------------------\n');

    [ref_step_lqg, ~] = generate_reference_trajectory('step', p.ts, T_sim, struct('t_step', t_step, 'r_step', [0; 0; 1; 0.5]));
    [ref_step_fuz, ~] = generate_reference_trajectory('step', p.ts, T_sim, struct('t_step', t_step, 'r_step', [1; 0; 0; 0.5]));

    for nm = 1:2
        is_noisy  = (nm == 2);
        noise_cov = zeros(1, 12);
        if is_noisy
            noise_cov = (p.sig_meas.^2) * p.ts;
        end

        for ic = 1:4
            cname = ctrl_names{ic};
            switch cname
                case 'LQG'
                    vars = base_vars(plant, p, T_sim, ref_step_lqg, zeros(10,1), t_dist, zeros(4, 1), x0, noise_cov);
                    vars.K_lqr    = c_lqg.K_lqr;
                    vars.M_ref    = c_lqg.M_ref;
                    vars.A_kalman = c_lqg.A_kalman;
                    vars.L_pred   = c_lqg.L_pred;
                    sd = run_model_direct('Tricopter_LQG', vars, [1 2 3 6]);
                    z_ref_col = sd.x_ref(:, 3);
                    z_idx = 3;

                case 'LQI'
                    vars = base_vars(plant, p, T_sim, ref_step_lqg, zeros(10,1), t_dist, zeros(4, 1), x0, noise_cov);
                    vars.K_x      = c_lqi.K_x;
                    vars.K_i      = c_lqi.K_i;
                    vars.K_aw     = c_lqi.K_aw;
                    vars.A_kalman = c_lqi.A_kalman;
                    vars.L_pred   = c_lqi.L_pred;
                    sd = run_model_direct('Tricopter_LQI', vars, [1 2 3 6]);
                    z_ref_col = sd.x_ref(:, 3);
                    z_idx = 3;

                case 'Fuzzy_PD'
                    vars = base_vars(plant, p, T_sim, ref_step_fuz, zeros(10,1), t_dist, zeros(4, 1), x0, noise_cov);
                    vars = add_fuzzy_vars(vars, c_fuz, 0, true);
                    sd = run_model_direct('Tricopter_Fuzzy_PD', vars, [3 4 5 6]);
                    z_ref_col = sd.x_ref(:, 1);
                    z_idx = 1;

                case 'MPC'
                    vars = base_vars(plant, p, T_sim, ref_step_lqg, zeros(10,1), t_dist, zeros(4, 1), x0, noise_cov);
                    vars = add_mpc_vars(vars, c_mpc);
                    sd = run_model_direct('Tricopter_MPC', vars, [1 2 3 6]);
                    z_ref_col = sd.x_ref(:, 3);
                    z_idx = 3;
            end

            m_eval = evaluate_metrics(sd.t, sd.x_true(:, sd.track_idx), sd.x_ref, ...
                sd.u_sat, sd.x_true, t_step);
            e_eval = compute_energy(sd, p);
            n_t    = numel(sd.t);
            tail_i = max(1, floor(0.9 * n_t)):n_t;
            z_std  = std(sd.x_true(tail_i, 3));

            ch_z   = m_eval.channels(z_idx);
            ch_psi = m_eval.channels(4);

            fprintf('%-14s | %-5s | %6.2f | %6.2f | %7.2f | %7.4f | %7.4f | %7.2f | %7.4f | %7.2f | %7.3f | %6.2f\n', ...
                disp_names{ic}, noise_modes{nm}, ...
                ch_z.rise_time_s, ch_z.settling_time_s, ch_z.overshoot_pct, ch_z.steady_state_err, z_std, ...
                ch_psi.settling_time_s, ch_psi.steady_state_err, ...
                m_eval.peak_dT_N, m_eval.peak_Mx_Nm, m_eval.peak_alpha_deg);

            sd.controller  = disp_names{ic};
            sd.scenario    = noise_modes{nm};
            sd.energy      = e_eval;
            sd.z_ref_col   = z_ref_col;
            suiteA.(noise_modes{nm}).(cname).sim     = sd;
            suiteA.(noise_modes{nm}).(cname).metrics = m_eval;
            suiteA.(noise_modes{nm}).(cname).energy  = e_eval;
            suiteA.(noise_modes{nm}).(cname).z_std   = z_std;
        end
    end

    fprintf('\n======================================================================================================================\n');
    fprintf('SUITE A ENERGY CONSUMPTION (6-DOF Propulsion + Servo, V_batt = %.1f V, eta_drive = %.0f%%, Hover = %.1f W)\n', ...
        p.V_batt, p.eta_drive * 100, p.P_hover_elec);
    fprintf('======================================================================================================================\n');
    fprintf('%-14s | %-5s | %9s | %9s | %9s | %7s | %8s | %7s | %8s | %9s\n', ...
        'Controller', 'Mode', 'E_mech(J)', 'E_elec(J)', 'dE_Hov(J)', 'E(mAh)', 'P_avg(W)', 'P_pk(W)', 'Fly(min)', 'Effort Ju');
    fprintf('----------------------------------------------------------------------------------------------------------------------\n');
    for nm = 1:2
        mkey = noise_modes{nm};
        for ic = 1:4
            cname = ctrl_names{ic};
            ev = suiteA.(mkey).(cname).energy;
            fprintf('%-14s | %-5s | %9.1f | %9.1f | %+9.1f | %7.2f | %8.1f | %7.1f | %8.1f | %9.2f\n', ...
                disp_names{ic}, mkey, ...
                ev.E_mech_J, ev.E_elec_J, ev.dE_elec_J, ev.E_elec_mAh, ...
                ev.P_avg_W, ev.P_peak_W, ev.est_flight_min, ev.J_u);
        end
    end

    %% SUITE B: LQG vs LQI vs MPC Full 4-Ch under Nominal, Disturbance & Yaw=90 deg
    suiteB     = struct();
    cond_names = {'Nominal', 'Disturbance', 'Yaw90'};
    mb_ctrls   = {'LQG', 'LQI', 'MPC'};

    fprintf('\n===========================================================================================================\n');
    fprintf('SUITE B: Full 4-Channel 6-DOF — LQG vs LQI vs MPC (Nominal, +20%% Mass + Trim, & Yaw=90 deg)\n');
    fprintf('===========================================================================================================\n');
    fprintf('%-6s | %-11s | %13s | %13s | %13s | %13s | %10s | %8s\n', ...
        'Ctrl', 'Condition', 'X ts / ess', 'Y ts / ess', 'Z ts / ess', 'Psi ts / ess', '|a|max', 'E_elec');
    fprintf('-----------------------------------------------------------------------------------------------------------\n');

    for icond = 1:3
        d_ext = zeros(4, 1);
        r_b   = [1; 1; 1; 0.5];
        T_b   = T_sim;
        if icond == 2
            d_ext = [-2.94; 0; 0; -0.0414];
        elseif icond == 3
            r_b = [1; 1; 1; pi/2];
            T_b = 12.0;
        end
        [ref_b, ~] = generate_reference_trajectory('step', p.ts, T_b, struct('t_step', t_step, 'r_step', r_b));

        for ic = 1:3
            cname = mb_ctrls{ic};
            vars  = base_vars(plant, p, T_b, ref_b, zeros(10,1), t_dist, d_ext, x0, zeros(1, 12));
            if strcmp(cname, 'LQG')
                vars.K_lqr    = c_lqg.K_lqr;
                vars.M_ref    = c_lqg.M_ref;
                vars.A_kalman = c_lqg.A_kalman;
                vars.L_pred   = c_lqg.L_pred;
                sd = run_model_direct('Tricopter_LQG', vars, [1 2 3 6]);
            elseif strcmp(cname, 'LQI')
                vars.K_x      = c_lqi.K_x;
                vars.K_i      = c_lqi.K_i;
                vars.K_aw     = c_lqi.K_aw;
                vars.A_kalman = c_lqi.A_kalman;
                vars.L_pred   = c_lqi.L_pred;
                sd = run_model_direct('Tricopter_LQI', vars, [1 2 3 6]);
            else
                vars = add_mpc_vars(vars, c_mpc);
                sd = run_model_direct('Tricopter_MPC', vars, [1 2 3 6]);
            end

            m_eval = evaluate_metrics(sd.t, sd.x_true(:, [1 2 3 6]), sd.x_ref, ...
                sd.u_sat, sd.x_true, t_step);
            e_eval = compute_energy(sd, p);
            ch = m_eval.channels;

            fprintf('%-6s | %-11s | %5.2fs/%6.4f | %5.2fs/%6.4f | %5.2fs/%6.4f | %5.2fs/%6.4f | %6.2f deg | %7.1fJ\n', ...
                cname, cond_names{icond}, ...
                ch(1).settling_time_s, ch(1).steady_state_err, ...
                ch(2).settling_time_s, ch(2).steady_state_err, ...
                ch(3).settling_time_s, ch(3).steady_state_err, ...
                ch(4).settling_time_s, ch(4).steady_state_err, ...
                m_eval.peak_alpha_deg, e_eval.E_elec_J);

            sd.controller = cname;
            sd.scenario   = cond_names{icond};
            sd.energy     = e_eval;
            suiteB.(cond_names{icond}).(cname).sim     = sd;
            suiteB.(cond_names{icond}).(cname).metrics = m_eval;
            suiteB.(cond_names{icond}).(cname).energy  = e_eval;
        end
    end

    %% SUITE C: Task 1 (Step Hover [1,1,1,0.5]) & Task 2 (Round-Trip Circle Mission)
    suiteC = struct();
    T_t1   = 10.0;
    t_step1 = 1.0;
    T_t2   = 45.0;
    tgt_1  = [1.0; 1.0; 1.0; 0.5];
    z_2    = 2.0; r_2 = 1.5; per_2 = 10.0;

    mcfg_t1 = zeros(10, 1);
    mcfg_t2 = [2; r_2; z_2; per_2; 0; 0.12; 0.25; 0.25; p.ts; 0.20];

    [ref_t1, info_t1] = generate_reference_trajectory('step', p.ts, T_t1, ...
        struct('t_step', t_step1, 'r_step', tgt_1));
    info_t1.task_type = 'setpoint';
    info_t1.target    = tgt_1;
    ref_zero_t2 = timeseries(zeros(2, 4), [0; T_t2], 'Name', 'ref_traj');
    info_t2     = struct('task_type', 'circle', 'T_sim', T_t2, 'eval_start_t', 0.0, 'z_alt', z_2, 'radius', r_2, 'period', per_2);

    task_specs = {
        'Setpoint',       'Setpoint', T_t1, mcfg_t1, info_t1, ref_t1,      'Ideal', zeros(1, 12)
        'Circle',         'Circle',   T_t2, mcfg_t2, info_t2, ref_zero_t2, 'Ideal', zeros(1, 12)
        'Setpoint_Noisy', 'Setpoint', T_t1, mcfg_t1, info_t1, ref_t1,      'Noisy', (p.sig_meas.^2) * p.ts
        'Circle_Noisy',   'Circle',   T_t2, mcfg_t2, info_t2, ref_zero_t2, 'Noisy', (p.sig_meas.^2) * p.ts
    };
    ch_3d = {'X (m)', 'Y (m)', 'Z (m)', 'Yaw (rad)'};

    fprintf('\n============================================================================================================================\n');
    fprintf('SUITE C: Task 1 (Step Hover [1, 1, 1, 0.5]) & Task 2 (Round-Trip Circle Orbit) Across 4 Controllers\n');
    fprintf('============================================================================================================================\n');
    fprintf('%-14s | %-8s | %-5s | %-5s | %8s | %9s | %7s | %8s | %7s | %8s\n', ...
        'Controller', 'Task', 'Noise', 'Done', 'Time(s)', 'E_elec(J)', 'E(mAh)', 'P_avg(W)', 'P_pk(W)', 'RMSE/Err');
    fprintf('----------------------------------------------------------------------------------------------------------------------------\n');

    for it = 1:size(task_specs, 1)
        skey     = task_specs{it, 1};
        tname    = task_specs{it, 2};
        T_cur    = task_specs{it, 3};
        mcfg_cur = task_specs{it, 4};
        info_cur = task_specs{it, 5};
        ref_cur  = task_specs{it, 6};
        n_lbl    = task_specs{it, 7};
        ncov_cur = task_specs{it, 8};

        for ic = 1:4
            cname = ctrl_names{ic};
            vars  = base_vars(plant, p, T_cur, ref_cur, mcfg_cur, t_dist, zeros(4, 1), x0, ncov_cur);
            switch cname
                case 'LQG'
                    vars.K_lqr    = c_lqg.K_lqr;
                    vars.M_ref    = c_lqg.M_ref;
                    vars.A_kalman = c_lqg.A_kalman;
                    vars.L_pred   = c_lqg.L_pred;
                    sd = run_model_direct('Tricopter_LQG', vars, [1 2 3 6]);
                case 'LQI'
                    vars.K_x      = c_lqi.K_x;
                    vars.K_i      = c_lqi.K_i;
                    vars.K_aw     = c_lqi.K_aw;
                    vars.A_kalman = c_lqi.A_kalman;
                    vars.L_pred   = c_lqi.L_pred;
                    sd = run_model_direct('Tricopter_LQI', vars, [1 2 3 6]);
                case 'Fuzzy_PD'
                    vars = add_fuzzy_vars(vars, c_fuz, 1, true);
                    sd = run_model_direct('Tricopter_Fuzzy_PD', vars, [1 2 3 6]);
                case 'MPC'
                    vars = add_mpc_vars(vars, c_mpc);
                    sd = run_model_direct('Tricopter_MPC', vars, [1 2 3 6]);
            end

            m_eval   = evaluate_metrics(sd.t, sd.x_true(:, [1 2 3 6]), sd.x_ref, ...
                sd.u_sat, sd.x_true, info_cur.eval_start_t, '', ch_3d, info_cur);
            e_eval   = compute_energy(sd, p);
            t_comp   = sd.t(end);
            if strcmpi(tname, 'Circle')
                done_ok  = (t_comp < T_cur - 2 * p.ts);
                done_lbl = 'YES'; if ~done_ok, done_lbl = 'NO'; end
                metric_v = norm(sd.x_true(end, 1:3));
            else
                done_ok  = all([m_eval.channels.pass_spec]);
                done_lbl = 'PASS'; if ~done_ok, done_lbl = 'FAIL'; end
                metric_v = m_eval.rmse_3d;
            end

            fprintf('%-14s | %-8s | %-5s | %-5s | %8.2f | %9.1f | %7.2f | %8.1f | %7.1f | %8.4f\n', ...
                disp_names{ic}, tname, n_lbl, done_lbl, t_comp, ...
                e_eval.E_elec_J, e_eval.E_elec_mAh, e_eval.P_avg_W, e_eval.P_peak_W, metric_v);

            sd.controller        = disp_names{ic};
            sd.scenario          = sprintf('%s - %s', tname, n_lbl);
            sd.task_type         = info_cur.task_type;
            sd.traj_info         = info_cur;
            sd.t_complete        = t_comp;
            sd.mission_completed = done_ok;
            sd.energy            = e_eval;
            suiteC.(skey).(cname).sim     = sd;
            suiteC.(skey).(cname).metrics = m_eval;
            suiteC.(skey).(cname).energy  = e_eval;
        end
    end

    results.suiteA = suiteA;
    results.suiteB = suiteB;
    results.suiteC = suiteC;

    %% Overlay Comparison Figures (English Publication Styled)
    if show_plots
        pal        = apply_thesis_style();
        col_list   = {pal.blue, pal.red, pal.green, pal.purple};
        style_list = {'-.', '-', ':', '--'};
        disp_names = {'LQG', 'LQI', 'Fuzzy PD + LPF', 'MPC'};

        % Figure 1: Suite A (Z & Yaw under Ideal vs Noisy)
        f1  = figure('Name', 'Benchmark Suite A: Altitude & Yaw Comparison', 'NumberTitle', 'off');
        tl1 = tiledlayout(f1, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        for nm = 1:2
            mode_key = noise_modes{nm};
            ax_z = nexttile(tl1, nm); hold(ax_z, 'on');
            plot(ax_z, suiteA.(mode_key).LQI.sim.t, suiteA.(mode_key).LQI.sim.z_ref_col, ...
                ':', 'Color', pal.black, 'LineWidth', 1.4, 'DisplayName', 'Reference');
            for ic = 1:4
                sd = suiteA.(mode_key).(ctrl_names{ic}).sim;
                plot(ax_z, sd.t, sd.x_true(:, 3), style_list{ic}, 'Color', col_list{ic}, ...
                    'LineWidth', 1.6, 'DisplayName', disp_names{ic});
            end
            ylabel(ax_z, 'Altitude Z (m)');
            title(ax_z, ['Altitude Z (' mode_key ')']);
            legend(ax_z, 'Location', 'best'); hold(ax_z, 'off');

            ax_psi = nexttile(tl1, nm + 2); hold(ax_psi, 'on');
            plot(ax_psi, suiteA.(mode_key).LQI.sim.t, rad2deg(suiteA.(mode_key).LQI.sim.x_ref(:, 4)), ...
                ':', 'Color', pal.black, 'LineWidth', 1.4, 'DisplayName', 'Reference');
            for ic = 1:4
                sd = suiteA.(mode_key).(ctrl_names{ic}).sim;
                plot(ax_psi, sd.t, rad2deg(sd.x_true(:, 6)), style_list{ic}, 'Color', col_list{ic}, ...
                    'LineWidth', 1.6, 'DisplayName', disp_names{ic});
            end
            xlabel(ax_psi, 'Time (s)'); ylabel(ax_psi, 'Yaw \psi (deg)');
            title(ax_psi, ['Yaw Angle (' mode_key ')']);
            legend(ax_psi, 'Location', 'best'); hold(ax_psi, 'off');
        end
        title(tl1, 'Suite A: LQG vs LQI vs Fuzzy PD + LPF vs MPC on 6-DOF Mixer');
        apply_thesis_style(f1, 18.0, 12.0, '');

        % Figure 2: Suite C Missions (Task 1 & Task 2)
        f2  = figure('Name', 'Benchmark Suite C: Round-Trip Missions', 'NumberTitle', 'off');
        tl2 = tiledlayout(f2, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

        ax2_1 = nexttile(tl2); hold(ax2_1, 'on');
        plot(ax2_1, suiteC.Setpoint.LQI.sim.t, suiteC.Setpoint.LQI.sim.x_ref(:, 3), 'k--', ...
            'LineWidth', 1.3, 'DisplayName', 'Ref Z = 1.0 m');
        for ic = 1:4
            sd = suiteC.Setpoint.(ctrl_names{ic}).sim;
            ts_z = suiteC.Setpoint.(ctrl_names{ic}).metrics.channels(3).settling_time_s;
            plot(ax2_1, sd.t, sd.x_true(:, 3), style_list{ic}, 'Color', col_list{ic}, ...
                'LineWidth', 1.6, 'DisplayName', sprintf('%s (t_{s,Z}=%.2fs)', disp_names{ic}, ts_z));
        end
        xlabel(ax2_1, 'Time (s)'); ylabel(ax2_1, 'Altitude Z (m)');
        title(ax2_1, 'Task 1: Step Hover [1, 1, 1, 0.5] (t_{step}=1.0 s)');
        legend(ax2_1, 'Location', 'southeast'); hold(ax2_1, 'off');

        ax2_2 = nexttile(tl2); hold(ax2_2, 'on');
        th_c = linspace(0, 2*pi, 80);
        plot(ax2_2, r_2*cos(th_c), r_2*sin(th_c), 'k--', 'LineWidth', 1.4, 'DisplayName', 'Ref Circle');
        for ic = 1:4
            sd = suiteC.Circle.(ctrl_names{ic}).sim;
            plot(ax2_2, sd.x_true(:, 1), sd.x_true(:, 2), style_list{ic}, 'Color', col_list{ic}, ...
                'LineWidth', 1.6, 'DisplayName', sprintf('%s (t=%.2fs)', disp_names{ic}, sd.t_complete));
        end
        axis(ax2_2, 'equal');
        xlabel(ax2_2, 'X (m)'); ylabel(ax2_2, 'Y (m)');
        title(ax2_2, sprintf('Task 2: Circle Orbit at Z = %.1f m', z_2));
        legend(ax2_2, 'Location', 'southoutside', 'NumColumns', 2); hold(ax2_2, 'off');

        title(tl2, 'Suite C: Task 1 Step Hover & Task 2 Round-Trip Circle (4 Controllers)');
        apply_thesis_style(f2, 19.5, 10.2, '');
    end
end

function vars = base_vars(plant, p, T_sim, ref_traj, mission_cfg, t_dist, d_ext, x0, noise_cov)
    vars = struct( ...
        'A',           plant.A, ...
        'B',           plant.B, ...
        'C',           plant.C, ...
        'D',           plant.D, ...
        'Ad',          plant.Ad, ...
        'Bd',          plant.Bd, ...
        'Cd',          plant.Cd, ...
        'Dd',          plant.Dd, ...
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
end

function vars = add_fuzzy_vars(vars, c_fuz, use_xy_outer, use_lpf)
    if nargin < 4 || isempty(use_lpf)
        use_lpf = true;
    end
    vars.Ce           = c_fuz.Ce;
    vars.Cd_gain      = c_fuz.Cd;
    vars.C0           = c_fuz.C0;
    vars.Ce_xy        = c_fuz.Ce_xy;
    vars.Cd_xy        = c_fuz.Cd_xy;
    vars.C0_xy        = c_fuz.C0_xy;
    if use_lpf
        vars.tau_f    = c_fuz.tau_f_lpf;
        vars.tau_f_xy = c_fuz.tau_f_xy_lpf;
    else
        vars.tau_f    = c_fuz.tau_f_raw;
        vars.tau_f_xy = c_fuz.tau_f_xy_raw;
    end
    vars.use_xy_outer = double(use_xy_outer);
end

function vars = add_mpc_vars(vars, c_mpc)
    vars.T_mpc      = c_mpc.T_mpc;
    vars.A_kal_obs  = c_mpc.A_kal_obs;
    vars.B_obs      = c_mpc.B_obs;
    vars.L_pred_obs = c_mpc.L_pred_obs;
    vars.K_inf      = c_mpc.K_inf;
    vars.Linv       = c_mpc.Linv;
    vars.f_qp       = c_mpc.f_qp;
    vars.A_ineq     = c_mpc.A_ineq;
    vars.b_const    = c_mpc.b_const;
    vars.B_dx       = c_mpc.B_dx;
    vars.B_uss      = c_mpc.B_uss;
    vars.B_uprev    = c_mpc.B_uprev;
    vars.B_attss    = c_mpc.B_attss;
    vars.p_mpc_eq   = c_mpc.p_mpc_eq;
end

function sd = run_model_direct(mdl_name, vars, track_idx)
    ensure_fresh_models(mdl_name);
    simIn = Simulink.SimulationInput(mdl_name);
    fn    = fieldnames(vars);
    for i = 1:numel(fn)
        simIn = simIn.setVariable(fn{i}, vars.(fn{i}));
    end
    out = sim(simIn);

    t      = out.x_true.Time(:);
    n_t    = numel(t);
    sd.t            = t;
    sd.x_ref        = normalize_ts(out.x_ref,        n_t);
    sd.x_true       = normalize_ts(out.x_true,       n_t);
    sd.u_sat        = normalize_ts(out.u_sat,        n_t);
    sd.u_raw        = normalize_ts(out.u_raw,        n_t);
    sd.w_rotors     = normalize_ts(out.w_rotors,     n_t);
    sd.alpha_actual = normalize_ts(out.alpha_actual, n_t);
    sd.alpha_actual = sd.alpha_actual(:);
    sd.track_idx    = track_idx;
end

function M = normalize_ts(ts_obj, n_t)
    M = squeeze(ts_obj.Data);
    if size(M, 1) ~= n_t && size(M, 2) == n_t
        M = M.';
    end
end
