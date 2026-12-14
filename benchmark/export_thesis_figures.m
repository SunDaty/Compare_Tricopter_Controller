function summary = export_thesis_figures(show_on_screen)
% EXPORT_THESIS_FIGURES Generate and export 24 English 300-DPI figures for LQG, LQI, Fuzzy PD + LPF & MPC.

    if nargin < 1 || isempty(show_on_screen)
        show_on_screen = false;
    end

    proj_root = setup_project();
    fig_dir   = fullfile(proj_root, 'figures');
    if ~isfolder(fig_dir)
        mkdir(fig_dir);
    end

    % Clean up obsolete 3-controller snapshots if present (keep standalone report PNGs intact)
    obsolete = {'Fig_Bonus_6_3D_Tricopter_3Controllers.png', 'Fig_Task2_Circle_3D_3Controllers.png'};
    for i = 1:numel(obsolete)
        fp_old = fullfile(fig_dir, obsolete{i});
        if isfile(fp_old), delete(fp_old); end
    end

    vis_str = 'off';
    if show_on_screen
        vis_str = 'on';
    end

    p     = tricopter_params();
    plant = tricopter_linear_model(p);
    pal   = apply_thesis_style();

    base_opts = struct('mode', 'thesis', 'lang', 'en', 'angle_unit', 'deg', 'visible', vis_str);
    files = {};

    %% 1-3. LQG Thesis Figures (r = [1, 1, 1, 0.5], t_step = 1.0 s)
    [sd_lqg, m_lqg] = run_lqg_sim('thesis', false);
    figs_lqg  = plot_tricopter_results(sd_lqg, p, 'LQG', base_opts);
    lqg_names = {'Fig_5_5_LQG_Trajectory.png', 'Fig_5_6_LQG_Attitude.png', 'Fig_5_7_LQG_Controls.png'};
    lqg_sizes = [16.0 9.5; 16.0 11.0; 16.0 12.2];
    for k = 1:3
        fpath = fullfile(fig_dir, lqg_names{k});
        apply_thesis_style(figs_lqg(k), lqg_sizes(k, 1), lqg_sizes(k, 2), fpath);
        files{end + 1} = fpath; %#ok<AGROW>
        if ~show_on_screen, close(figs_lqg(k)); end
    end

    %% 4-6. LQI Thesis Figures (r = [1, 1, 1, 0.5], t_step = 1.0 s, 12-ch noise)
    [sd_lqi, m_lqi] = run_lqi_sim('thesis', false);
    figs_lqi  = plot_tricopter_results(sd_lqi, p, 'LQI + Anti-Windup', base_opts);
    lqi_names = {'Fig_5_10_LQI_Trajectory.png', 'Fig_5_11_LQI_Attitude.png', 'Fig_5_12_LQI_Controls.png'};
    lqi_sizes = [16.0 9.5; 16.0 11.0; 16.0 12.2];
    for k = 1:3
        fpath = fullfile(fig_dir, lqi_names{k});
        apply_thesis_style(figs_lqi(k), lqi_sizes(k, 1), lqi_sizes(k, 2), fpath);
        files{end + 1} = fpath; %#ok<AGROW>
        if ~show_on_screen, close(figs_lqi(k)); end
    end

    %% 7-8. Fuzzy PD Ideal vs Noisy (Raw Unfiltered Diagnosis, Locked Synchronized Y-Scales)
    [sd_f0, m_f0] = run_fuzzy_sim('fuzzy_pd', 'thesis_ideal', false);
    [sd_fn, m_fn] = run_fuzzy_sim('fuzzy_pd', 'thesis_noisy', false);

    z_all   = [sd_f0.x_true(:, 3); sd_fn.x_true(:, 3); sd_fn.x_ref(:, 1)];
    z_lim   = [min(z_all) - 0.10, max(z_all) + 0.15];
    att_all = rad2deg([sd_f0.x_true(:, 4:6); sd_fn.x_true(:, 4:6)]);
    att_abs = max(2.0, max(abs(att_all(:))) * 1.15);
    att_lim = [-att_abs, att_abs];

    opts_f          = base_opts;
    opts_f.z_ylim   = z_lim;
    opts_f.att_ylim = att_lim;

    figs_f0 = plot_tricopter_results(sd_f0, p, 'Fuzzy PD (Ideal)', opts_f);
    fpath   = fullfile(fig_dir, 'Fig_5_21_FuzzyPD_Ideal.png');
    apply_thesis_style(figs_f0(1), 16.0, 11.0, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(figs_f0(1)); end

    opts_fn           = opts_f;
    opts_fn.show_meas = false;
    figs_fn = plot_tricopter_results(sd_fn, p, 'Fuzzy PD (12-Ch Sensor Noise)', opts_fn);
    fpath   = fullfile(fig_dir, 'Fig_5_23_FuzzyPD_Noisy.png');
    apply_thesis_style(figs_fn(1), 16.0, 11.0, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(figs_fn(1)); end

    %% 8b. Fuzzy PD + LPF Task 1 Step Hover (r = [1, 1, 1, 0.5], t_step = 1.0 s, Ideal)
    [sd_f_sp, m_f_sp] = run_fuzzy_sim('fuzzy_pd_lpf', 'setpoint', false);
    f_fsp  = figure('Name', 'Fuzzy PD + LPF Task 1 Step Hover', 'NumberTitle', 'off', 'Visible', vis_str);
    tl_fsp = tiledlayout(f_fsp, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax_fp1 = nexttile(tl_fsp); hold(ax_fp1, 'on');
    plot(ax_fp1, sd_f_sp.t, sd_f_sp.x_ref(:, 1), '--', 'Color', pal.black, 'LineWidth', 1.4, 'DisplayName', 'Ref = 1.0 m');
    plot(ax_fp1, sd_f_sp.t, sd_f_sp.x_true(:, 1), '-',  'Color', pal.blue,  'LineWidth', 1.6, 'DisplayName', 'x (m)');
    plot(ax_fp1, sd_f_sp.t, sd_f_sp.x_true(:, 2), '-.', 'Color', pal.green, 'LineWidth', 1.6, 'DisplayName', 'y (m)');
    plot(ax_fp1, sd_f_sp.t, sd_f_sp.x_true(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.7, 'DisplayName', 'z (m)');
    ylabel(ax_fp1, 'Position (m)');
    title(ax_fp1, 'Position Tracking X, Y, Z');
    xlim(ax_fp1, [0, 10]); ylim(ax_fp1, [-0.10, 1.22]);
    legend(ax_fp1, 'Location', 'southeast', 'NumColumns', 2); hold(ax_fp1, 'off');

    ax_fp2 = nexttile(tl_fsp); hold(ax_fp2, 'on');
    plot(ax_fp2, sd_f_sp.t, rad2deg(sd_f_sp.x_true(:, 4)), '-',  'Color', pal.blue,  'LineWidth', 1.5, 'DisplayName', '\phi (Roll)');
    plot(ax_fp2, sd_f_sp.t, rad2deg(sd_f_sp.x_true(:, 5)), '-.', 'Color', pal.green, 'LineWidth', 1.5, 'DisplayName', '\theta (Pitch)');
    yline(ax_fp2, 0, '--', 'Color', pal.black, 'LineWidth', 1.2, 'DisplayName', 'Ref = 0 deg');
    ylabel(ax_fp2, 'Angle (deg)');
    title(ax_fp2, 'Roll \phi & Pitch \theta Stabilization');
    xlim(ax_fp2, [0, 10]);
    legend(ax_fp2, 'Location', 'northeast', 'NumColumns', 3); hold(ax_fp2, 'off');

    ax_fp3 = nexttile(tl_fsp); hold(ax_fp3, 'on');
    plot(ax_fp3, sd_f_sp.t, rad2deg(sd_f_sp.x_ref(:, 4)), '--', 'Color', pal.black,  'LineWidth', 1.4, 'DisplayName', 'Ref = 28.65 deg');
    plot(ax_fp3, sd_f_sp.t, rad2deg(sd_f_sp.x_true(:, 6)), '-', 'Color', pal.purple, 'LineWidth', 1.7, 'DisplayName', '\psi (Yaw)');
    xlabel(ax_fp3, 'Time (s)'); ylabel(ax_fp3, 'Yaw \psi (deg)');
    title(ax_fp3, 'Yaw Tracking (\psi_{ref} = 0.5 rad = 28.65 deg)');
    xlim(ax_fp3, [0, 10]); ylim(ax_fp3, [-2.5, 39.0]);
    legend(ax_fp3, 'Location', 'southeast'); hold(ax_fp3, 'off');

    title(tl_fsp, 'Fuzzy PD + LPF — Task 1 Step Hover [1, 1, 1, 0.5] (t_{step} = 1.0 s)');
    fpath = fullfile(fig_dir, 'Fig_5_21_FuzzyPD_LPF_Setpoint.png');
    apply_thesis_style(f_fsp, 16.0, 12.2, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f_fsp); end

    %% 9. Noise Robustness Comparison: Fuzzy PD (No LPF) vs Fuzzy PD + LPF vs LQG vs LQI vs MPC
    [sd_fn_lpf, m_fn_lpf] = run_fuzzy_sim('fuzzy_pd_lpf', 'thesis_noisy', false);
    sd_lqg_z = run_step_z_noisy('Tricopter_LQG', plant, p);
    sd_lqi_z = run_step_z_noisy('Tricopter_LQI', plant, p);
    sd_mpc_z = run_step_z_noisy('Tricopter_MPC', plant, p);

    f9  = figure('Name', 'Noise Robustness: Fuzzy PD vs LQG vs LQI vs MPC', 'NumberTitle', 'off', 'Visible', vis_str);
    tl9 = tiledlayout(f9, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax9_1 = nexttile(tl9); hold(ax9_1, 'on');
    plot(ax9_1, sd_f0.t,     sd_f0.x_ref(:, 1),    '--', 'Color', pal.black,  'LineWidth', 1.4, 'DisplayName', 'Reference Z_{ref}');
    plot(ax9_1, sd_fn.t,     sd_fn.x_true(:, 3),   ':',  'Color', pal.green,  'LineWidth', 1.4, 'DisplayName', 'Fuzzy PD (No LPF)');
    plot(ax9_1, sd_fn_lpf.t, sd_fn_lpf.x_true(:, 3),'--','Color', pal.orange, 'LineWidth', 1.6, 'DisplayName', 'Fuzzy PD + LPF');
    plot(ax9_1, sd_lqg_z.t,  sd_lqg_z.x_true(:, 3),'-.', 'Color', pal.blue,   'LineWidth', 1.5, 'DisplayName', 'LQG');
    plot(ax9_1, sd_lqi_z.t,  sd_lqi_z.x_true(:, 3),'-',  'Color', pal.red,    'LineWidth', 1.6, 'DisplayName', 'LQI + Anti-Windup');
    plot(ax9_1, sd_mpc_z.t,  sd_mpc_z.x_true(:, 3),'--', 'Color', pal.purple, 'LineWidth', 1.7, 'DisplayName', 'MPC (Constrained QP)');
    ylabel(ax9_1, 'Altitude Z (m)');
    title(ax9_1, 'Altitude Response Under 12-Channel Sensor Noise');
    lg9_1 = legend(ax9_1, 'Location', 'southeast', 'NumColumns', 2); lg9_1.FontSize = 7.6; hold(ax9_1, 'off');

    ax9_2 = nexttile(tl9); hold(ax9_2, 'on');
    plot(ax9_2, sd_fn.t,     sd_fn.u_sat(:, 2),    ':',  'Color', pal.green,  'LineWidth', 1.2, 'DisplayName', 'Fuzzy PD (No LPF)');
    plot(ax9_2, sd_fn_lpf.t, sd_fn_lpf.u_sat(:, 2),'--', 'Color', pal.orange, 'LineWidth', 1.5, 'DisplayName', 'Fuzzy PD + LPF');
    plot(ax9_2, sd_lqg_z.t,  sd_lqg_z.u_sat(:, 2), '-.', 'Color', pal.blue,   'LineWidth', 1.4, 'DisplayName', 'LQG');
    plot(ax9_2, sd_lqi_z.t,  sd_lqi_z.u_sat(:, 2), '-',  'Color', pal.red,    'LineWidth', 1.5, 'DisplayName', 'LQI + Anti-Windup');
    plot(ax9_2, sd_mpc_z.t,  sd_mpc_z.u_sat(:, 2), '--', 'Color', pal.purple, 'LineWidth', 1.5, 'DisplayName', 'MPC (Constrained QP)');
    xlabel(ax9_2, 'Time (s)');
    ylabel(ax9_2, 'Roll Torque M_x (N\cdotm)');
    title(ax9_2, 'Control Effort & Chattering Suppression via PT1 LPF / Kalman Observer');
    lg9_2 = legend(ax9_2, 'Location', 'northeast', 'NumColumns', 2); lg9_2.FontSize = 7.6; hold(ax9_2, 'off');

    linkaxes([ax9_1, ax9_2], 'x'); xlim(ax9_1, [0, p.T_sim]);
    title(tl9, 'Measurement Noise Robustness: PT1 LPF Effect & LQG / LQI / MPC Comparison');
    fpath = fullfile(fig_dir, 'Fig_5_27_Fuzzy_Noise_Comparison.png');
    apply_thesis_style(f9, 16.5, 11.8, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f9); end

    %% 10. Bonus 1: LQI Anti-Windup OFF vs Back-Calculation AW ON
    [sd_aw_off, m_aw_off] = run_lqi_sim('saturation', false, struct(), false);
    [sd_aw_on,  m_aw_on]  = run_lqi_sim('saturation', false, struct(), true);

    f10  = figure('Name', 'Bonus 1: Back-Calculation Anti-Windup Effectiveness', 'NumberTitle', 'off', 'Visible', vis_str);
    tl10 = tiledlayout(f10, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax10_1 = nexttile(tl10); hold(ax10_1, 'on');
    plot(ax10_1, sd_aw_on.t,  sd_aw_on.x_ref(:, 3),  '--', 'Color', pal.black, 'LineWidth', 1.4, 'DisplayName', 'Reference Z_{ref} = 15 m');
    plot(ax10_1, sd_aw_off.t, sd_aw_off.x_true(:, 3),'-.', 'Color', pal.blue,  'LineWidth', 1.7, 'DisplayName', 'LQI without Anti-Windup');
    plot(ax10_1, sd_aw_on.t,  sd_aw_on.x_true(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.8, 'DisplayName', 'LQI with Back-Calc AW');
    ylabel(ax10_1, 'Altitude Z (m)');
    title(ax10_1, 'Altitude Response During Large Saturation Step (r_Z = 15 m, r_\psi = 5 rad)');
    legend(ax10_1, 'Location', 'best'); hold(ax10_1, 'off');

    ax10_2 = nexttile(tl10); hold(ax10_2, 'on');
    plot(ax10_2, sd_aw_off.t, sd_aw_off.u_raw(:, 1), '-.', 'Color', pal.blue,  'LineWidth', 1.5, 'DisplayName', '\Delta T_{raw} (No AW)');
    plot(ax10_2, sd_aw_on.t,  sd_aw_on.u_raw(:, 1),  '-',  'Color', pal.red,   'LineWidth', 1.6, 'DisplayName', '\Delta T_{raw} (Back-Calc AW)');
    plot(ax10_2, sd_aw_on.t,  sd_aw_on.u_sat(:, 1),  '-',  'Color', pal.green, 'LineWidth', 1.5, 'DisplayName', '\Delta T_{sat} (Applied)');
    yline(ax10_2, p.u_max(1), ':', 'Color', pal.gray, 'LineWidth', 1.1, 'DisplayName', 'Saturation Limit (+15 N)');
    xlabel(ax10_2, 'Time (s)');
    ylabel(ax10_2, 'Thrust Perturbation \Delta T (N)');
    title(ax10_2, 'Raw Control Command (u_{raw}) vs Saturated Command (u_{sat})');
    legend(ax10_2, 'Location', 'best'); hold(ax10_2, 'off');

    linkaxes([ax10_1, ax10_2], 'x'); xlim(ax10_1, [0, sd_aw_on.t(end)]);
    title(tl10, 'Back-Calculation Anti-Windup Effectiveness Under Actuator Saturation');
    fpath = fullfile(fig_dir, 'Fig_Bonus_1_LQI_AntiWindup.png');
    apply_thesis_style(f10, 16.0, 11.5, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f10); end

    %% 11. Bonus 2: 6-DOF Physical Actuators (BLDC Rotor RPM + Actual Tail Servo)
    [sd_lqi_y90, m_lqi_y90] = run_lqi_sim('yaw90', false);
    f11  = figure('Name', 'Bonus 2: 6-DOF Mixer Physical Actuators', 'NumberTitle', 'off', 'Visible', vis_str);
    tl11 = tiledlayout(f11, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax11_1 = nexttile(tl11); hold(ax11_1, 'on');
    rpm = sd_lqi_y90.w_rotors * 60 / (2 * pi);
    plot(ax11_1, sd_lqi_y90.t, rpm(:, 1), '-',  'Color', pal.blue,  'LineWidth', 1.5, 'DisplayName', '\omega_1 (Front-Right)');
    plot(ax11_1, sd_lqi_y90.t, rpm(:, 2), '-.', 'Color', pal.green, 'LineWidth', 1.5, 'DisplayName', '\omega_2 (Front-Left)');
    plot(ax11_1, sd_lqi_y90.t, rpm(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.6, 'DisplayName', '\omega_3 (Tail)');
    yline(ax11_1, p.w_hover * 60 / (2 * pi), '--', 'Color', pal.black, 'LineWidth', 1.1, 'DisplayName', 'Hover Speed (5866 RPM)');
    ylabel(ax11_1, 'Rotor Speed (RPM)');
    title(ax11_1, 'BLDC Rotor Speeds via Y-Frame 6-DOF Mixer');
    legend(ax11_1, 'Location', 'best'); hold(ax11_1, 'off');

    ax11_2 = nexttile(tl11); hold(ax11_2, 'on');
    a_cmd = rad2deg(p.alpha_trim + sd_lqi_y90.u_sat(:, 4));
    a_act = rad2deg(sd_lqi_y90.alpha_actual);
    plot(ax11_2, sd_lqi_y90.t, a_cmd, '--', 'Color', pal.red,  'LineWidth', 1.4, 'DisplayName', '\alpha_{cmd} (Commanded)');
    plot(ax11_2, sd_lqi_y90.t, a_act, '-',  'Color', pal.blue, 'LineWidth', 1.7, 'DisplayName', '\alpha_{actual} (Actual, \tau_s = 30 ms)');
    yline(ax11_2, rad2deg(p.alpha_trim), ':', 'Color', pal.gray, 'LineWidth', 1.1, 'DisplayName', 'Hover Trim (2.37 deg)');
    xlabel(ax11_2, 'Time (s)');
    ylabel(ax11_2, 'Servo Angle \alpha (deg)');
    title(ax11_2, 'Tail Servo Tilt Angle (Actual vs Commanded)');
    legend(ax11_2, 'Location', 'best'); hold(ax11_2, 'off');

    linkaxes([ax11_1, ax11_2], 'x'); xlim(ax11_1, [0, sd_lqi_y90.t(end)]);
    title(tl11, '6-DOF Nonlinear Plant + Mixer Physical Actuator Verification (LQI, Yaw = 90 deg)');
    fpath = fullfile(fig_dir, 'Fig_Bonus_2_6DOF_Actuators.png');
    apply_thesis_style(f11, 16.0, 11.5, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f11); end

    %% 12. Bonus 3: LQG vs LQI vs MPC Disturbance Rejection
    [sd_lqg_dist, m_lqg_dist] = run_lqg_sim('disturbance', false);
    [sd_lqi_dist, m_lqi_dist] = run_lqi_sim('disturbance', false);
    [sd_mpc_dist, m_mpc_dist] = run_mpc_sim('disturbance', false);

    f12  = figure('Name', 'Bonus 3: LQG vs LQI vs MPC Disturbance Rejection', 'NumberTitle', 'off', 'Visible', vis_str);
    tl12 = tiledlayout(f12, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax12_1 = nexttile(tl12); hold(ax12_1, 'on');
    plot(ax12_1, sd_lqi_dist.t, sd_lqi_dist.x_ref(:, 3),  ':',  'Color', pal.black,  'LineWidth', 1.4, 'DisplayName', 'Reference Z_{ref}');
    plot(ax12_1, sd_lqg_dist.t, sd_lqg_dist.x_true(:, 3), '-.', 'Color', pal.blue,   'LineWidth', 1.6, 'DisplayName', sprintf('LQG (%.3f m droop)', m_lqg_dist.channels(3).steady_state_err));
    plot(ax12_1, sd_lqi_dist.t, sd_lqi_dist.x_true(:, 3), '-',  'Color', pal.red,    'LineWidth', 1.7, 'DisplayName', 'LQI (integral action, e_{ss} \approx 0)');
    plot(ax12_1, sd_mpc_dist.t, sd_mpc_dist.x_true(:, 3), '--', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', 'MPC (16-state dist. observer, e_{ss} \approx 0)');
    xline(ax12_1, 5.0, ':', 'Disturbance at t = 5s', 'Color', pal.orange, 'LineWidth', 1.2, ...
        'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    ylim(ax12_1, [-0.08, 1.15]);
    ylabel(ax12_1, 'Altitude Z (m)');
    title(ax12_1, 'Altitude Rejection Under +20% Mass Step (-2.94 N)');
    legend(ax12_1, 'Location', 'southeast'); hold(ax12_1, 'off');

    ax12_2 = nexttile(tl12); hold(ax12_2, 'on');
    plot(ax12_2, sd_lqi_dist.t, rad2deg(sd_lqi_dist.x_ref(:, 4)),  ':',  'Color', pal.black,  'LineWidth', 1.4, 'DisplayName', 'Reference \psi_{ref}');
    plot(ax12_2, sd_lqg_dist.t, rad2deg(sd_lqg_dist.x_true(:, 6)), '-.', 'Color', pal.blue,   'LineWidth', 1.6, 'DisplayName', 'LQG');
    plot(ax12_2, sd_lqi_dist.t, rad2deg(sd_lqi_dist.x_true(:, 6)), '-',  'Color', pal.red,    'LineWidth', 1.7, 'DisplayName', 'LQI');
    plot(ax12_2, sd_mpc_dist.t, rad2deg(sd_mpc_dist.x_true(:, 6)), '--', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', 'MPC');
    xline(ax12_2, 5.0, ':', 'Color', pal.orange, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    ylim(ax12_2, [-2.0, 35.0]);
    xlabel(ax12_2, 'Time (s)');
    ylabel(ax12_2, 'Yaw Angle \psi (deg)');
    title(ax12_2, 'Yaw Rejection Under Tail Trim Offset (-2.37 deg)');
    legend(ax12_2, 'Location', 'southeast'); hold(ax12_2, 'off');

    linkaxes([ax12_1, ax12_2], 'x'); xlim(ax12_1, [0, p.T_sim]);
    title(tl12, 'Constant Load & Tail-Trim Disturbance Rejection: LQG vs LQI vs MPC');
    fpath = fullfile(fig_dir, 'Fig_Bonus_3_LQG_vs_LQI_Disturbance.png');
    apply_thesis_style(f12, 16.5, 11.8, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f12); end

    %% 13. Bonus 4: Static 3D Trajectory Comparison (Yaw = 90 deg)
    [sd_lqg_y90, ~] = run_lqg_sim('yaw90', false);
    [sd_mpc_y90, m_mpc_y90] = run_mpc_sim('yaw90', false);
    f13  = figure('Name', 'Bonus 4: 3D Trajectory Comparison (Yaw = 90 deg)', 'NumberTitle', 'off', 'Visible', vis_str);
    ax13 = axes(f13); hold(ax13, 'on');
    plot3(ax13, sd_lqg_y90.x_true(:, 1), sd_lqg_y90.x_true(:, 2), sd_lqg_y90.x_true(:, 3), ...
        '-.', 'Color', pal.blue,   'LineWidth', 1.6, 'DisplayName', 'LQG Trajectory');
    plot3(ax13, sd_lqi_y90.x_true(:, 1), sd_lqi_y90.x_true(:, 2), sd_lqi_y90.x_true(:, 3), ...
        '-',  'Color', pal.red,    'LineWidth', 1.9, 'DisplayName', 'LQI Trajectory (R_z^T Rotation)');
    plot3(ax13, sd_mpc_y90.x_true(:, 1), sd_mpc_y90.x_true(:, 2), sd_mpc_y90.x_true(:, 3), ...
        '--', 'Color', pal.purple, 'LineWidth', 1.9, 'DisplayName', 'MPC Trajectory (Offset-Free QP)');
    scatter3(ax13, 0, 0, 0, 65, 'ko', 'filled', 'DisplayName', 'Start (0,0,0)');
    scatter3(ax13, 1, 1, 1, 90, 'g^', 'filled', 'MarkerEdgeColor', 'k', 'DisplayName', 'Target (1,1,1), \psi = 90 deg');

    q_idx = round(linspace(1, numel(sd_lqi_y90.t), 14));
    ux = 0.18 * cos(sd_lqi_y90.x_true(q_idx, 6));
    uy = 0.18 * sin(sd_lqi_y90.x_true(q_idx, 6));
    uz = zeros(size(ux));
    quiver3(ax13, sd_lqi_y90.x_true(q_idx, 1), sd_lqi_y90.x_true(q_idx, 2), sd_lqi_y90.x_true(q_idx, 3), ...
        ux, uy, uz, 0, 'Color', pal.orange, 'LineWidth', 1.4, 'MaxHeadSize', 0.6, ...
        'DisplayName', 'Nose Heading \psi(t)');

    xlabel(ax13, 'X (m)'); ylabel(ax13, 'Y (m)'); zlabel(ax13, 'Z (m)');
    title(ax13, '3D Flight Path on 6-DOF Nonlinear Plant (Target [1, 1, 1] m, Yaw = 90 deg)');
    legend(ax13, 'Location', 'northwest');
    view(ax13, 42, 26); axis(ax13, 'equal');
    xlim(ax13, [-0.08, 1.25]); ylim(ax13, [-0.08, 1.25]); zlim(ax13, [-0.02, 1.15]);
    hold(ax13, 'off');

    fpath = fullfile(fig_dir, 'Fig_Bonus_4_3D_Trajectory_Yaw90.png');
    apply_thesis_style(f13, 16.0, 11.5, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f13); end

    %% Run Full Unified 4-Controller Benchmark (Suites A, B, and C)
    res_bench = compare_controllers(false);
    sA        = res_bench.suiteA;
    sC        = res_bench.suiteC;
    cnames    = {'LQG', 'LQI', 'Fuzzy_PD', 'MPC'};
    dnames    = {'LQG', 'LQI', 'Fuzzy PD + LPF', 'MPC'};
    c_cols    = {pal.blue, pal.red, pal.green, pal.purple};
    c_sty     = {'-.', '-', ':', '--'};

    %% 14. Bonus 5: Propulsion Electrical Power & Energy Consumption (Suite A, 4 Controllers)
    f14  = figure('Name', 'Bonus 5: Power & Energy Consumption Comparison', 'NumberTitle', 'off', 'Visible', vis_str);
    tl14 = tiledlayout(f14, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax14_1 = nexttile(tl14); hold(ax14_1, 'on');
    for ic = 1:4
        sd_n = sA.Noisy.(cnames{ic}).sim;
        plot(ax14_1, sd_n.t, sd_n.energy.P_elec, c_sty{ic}, 'Color', c_cols{ic}, ...
            'LineWidth', 1.6, 'DisplayName', dnames{ic});
    end
    yline(ax14_1, p.P_hover_elec, '--', 'Color', pal.black, 'LineWidth', 1.1, ...
        'DisplayName', sprintf('Hover Power (%.1f W)', p.P_hover_elec));
    xlabel(ax14_1, 'Time (s)');
    ylabel(ax14_1, 'Electrical Power P_{elec} (W)');
    title(ax14_1, 'Instantaneous Power Under 12-Channel Sensor Noise (Z = 1 m, \psi = 0.5 rad)');
    legend(ax14_1, 'Location', 'northeast', 'NumColumns', 2); hold(ax14_1, 'off');

    ax14_2 = nexttile(tl14); hold(ax14_2, 'on');
    dE_mat = zeros(4, 2);
    E_tot  = zeros(4, 2);
    for ic = 1:4
        dE_mat(ic, 1) = sA.Ideal.(cnames{ic}).energy.dE_elec_J;
        dE_mat(ic, 2) = sA.Noisy.(cnames{ic}).energy.dE_elec_J;
        E_tot(ic, 1)  = sA.Ideal.(cnames{ic}).energy.E_elec_J;
        E_tot(ic, 2)  = sA.Noisy.(cnames{ic}).energy.E_elec_J;
    end
    b = bar(ax14_2, dE_mat, 'grouped');
    b(1).FaceColor = pal.blue;
    b(2).FaceColor = pal.orange;
    set(ax14_2, 'XTick', 1:4, 'XTickLabel', dnames);
    ylabel(ax14_2, 'Excess Energy \DeltaE_{elec} (J)');
    title(ax14_2, sprintf('Excess Electrical Energy Above Static Hover (%.0f J over 10 s)', sA.Ideal.LQI.energy.E_hover_elec_J));
    legend(ax14_2, {'Ideal', '12-Ch Noisy'}, 'Location', 'northwest');
    ymax_b = max(dE_mat(:)) * 1.32;
    ylim(ax14_2, [0, ymax_b]);
    for col = 1:2
        for ic = 1:4
            x_txt = b(col).XEndPoints(ic);
            y_txt = b(col).YEndPoints(ic);
            text(ax14_2, x_txt, y_txt + 0.02 * ymax_b, ...
                sprintf('+%.1fJ\n(%.0fJ)', dE_mat(ic, col), E_tot(ic, col)), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
                'FontName', 'Times New Roman', 'FontSize', 7.8, 'Color', [0.08 0.08 0.08]);
        end
    end
    hold(ax14_2, 'off');

    title(tl14, 'Propulsion Power & Energy Analysis — 4 Controllers (3S LiPo 11.1 V, \eta = 80%)');
    fpath = fullfile(fig_dir, 'Fig_Bonus_5_Energy_Comparison.png');
    apply_thesis_style(f14, 17.8, 13.2, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f14); end

    %% 15. Bonus 6: 2x2 Minimalist 3D Snapshot (Suite A Noisy, 4 Controllers)
    sd_grid = {sA.Noisy.LQG.sim, sA.Noisy.LQI.sim, sA.Noisy.Fuzzy_PD.sim, sA.Noisy.MPC.sim};
    fpath   = fullfile(fig_dir, 'Fig_Bonus_6_3D_Tricopter_4Controllers.png');
    f15     = animate_tricopter_3d(sd_grid, p, struct('snapshot', true, 'visible', vis_str, ...
        'save_path', fpath, 'fig_title', '3D Step Hover Under 12-Ch Sensor Noise (4 Controllers)'));
    files{end + 1} = fpath;
    if ~show_on_screen, close(f15); end

    %% 16. Task 1: Step Hover [1, 1, 1, 0.5] Settling Comparison Across 4 Controllers
    f16  = figure('Name', 'Task 1: Step Hover Settling Comparison', 'NumberTitle', 'off', 'Visible', vis_str);
    tl16 = tiledlayout(f16, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ch_idx_t1  = [1, 2, 3, 6];
    ch_ref_t1  = [1, 2, 3, 4];
    ch_scale1  = [1.0, 1.0, 1.0, rad2deg(1)];
    ch_tgt_v1  = [1.0, 1.0, 1.0, rad2deg(0.5)];
    ch_ttl_t1  = {'X Position Tracking', 'Y Position Tracking', 'Altitude Z Tracking', 'Yaw \psi Tracking'};
    ch_ylbl_t1 = {'X (m)', 'Y (m)', 'Z (m)', 'Yaw \psi (deg)'};
    ch_ylim_t1 = {[-0.08, 1.18], [-0.08, 1.18], [-0.08, 1.18], [-2.5, 39.0]};

    for pch = 1:4
        ax_k = nexttile(tl16); hold(ax_k, 'on');
        tgt_val = ch_tgt_v1(pch);
        b_lo    = 0.98 * tgt_val;
        b_hi    = 1.02 * tgt_val;
        patch(ax_k, [1.0, 10.0, 10.0, 1.0], [b_lo, b_lo, b_hi, b_hi], [0.75 0.75 0.75], ...
            'FaceAlpha', 0.25, 'EdgeColor', 'none', 'DisplayName', '\pm2% Band');
        sd_ref_t1 = sC.Setpoint.LQI.sim;
        plot(ax_k, sd_ref_t1.t, sd_ref_t1.x_ref(:, ch_ref_t1(pch)) * ch_scale1(pch), '--', ...
            'Color', pal.black, 'LineWidth', 1.3, 'DisplayName', 'Ref');
        for ic = 1:4
            sd_t1 = sC.Setpoint.(cnames{ic}).sim;
            ts_ch = sC.Setpoint.(cnames{ic}).metrics.channels(pch).settling_time_s;
            if isfinite(ts_ch)
                ts_lbl = sprintf('%s (t_s=%.2fs)', dnames{ic}, ts_ch);
            else
                ts_lbl = sprintf('%s (t_s>9s)', dnames{ic});
            end
            lw = 1.60; if ic == 3, lw = 1.80; elseif ic == 4, lw = 1.75; end
            plot(ax_k, sd_t1.t, sd_t1.x_true(:, ch_idx_t1(pch)) * ch_scale1(pch), c_sty{ic}, ...
                'Color', c_cols{ic}, 'LineWidth', lw, 'DisplayName', ts_lbl);
        end
        xlim(ax_k, [0, 10]);
        ylim(ax_k, ch_ylim_t1{pch});
        if pch >= 3, xlabel(ax_k, 'Time (s)'); end
        ylabel(ax_k, ch_ylbl_t1{pch});
        title(ax_k, ch_ttl_t1{pch});
        lg_k = legend(ax_k, 'Location', 'southoutside', 'NumColumns', 2);
        lg_k.FontSize = 7.0;
        lg_k.ItemTokenSize = [12, 7];
        hold(ax_k, 'off');
    end

    title(tl16, 'Task 1 Step Hover [1, 1, 1, 0.5] (t_{step} = 1.0 s): 4 Controllers — t_s (\pm2%) & Accuracy');
    fpath = fullfile(fig_dir, 'Fig_Task1_Linear_Setpoint_Comparison.png');
    apply_thesis_style(f16, 19.0, 14.5, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f16); end

    %% 16b. Task 1: 2x2 Minimalist 3D Step Hover Snapshot (LQG | LQI | Fuzzy PD + LPF | MPC)
    sd_t1_grid = {sC.Setpoint.LQG.sim, sC.Setpoint.LQI.sim, sC.Setpoint.Fuzzy_PD.sim, sC.Setpoint.MPC.sim};
    fpath      = fullfile(fig_dir, 'Fig_Task1_Setpoint_3D_4Controllers.png');
    f16b       = animate_tricopter_3d(sd_t1_grid, p, struct('snapshot', true, 'shared_bounds', true, ...
        'visible', vis_str, 'save_path', fpath, 'fig_title', 'Task 1 Step Hover [1, 1, 1] m, Yaw = 0.5 rad (4 Controllers)'));
    files{end + 1} = fpath;
    if ~show_on_screen, close(f16b); end

    %% 17. Task 2: Round-Trip Circle Orbit (Z = 2.0 m, R = 1.5 m) — Ideal vs 12-Ch White Noise (4 Controllers)
    f17  = figure('Name', 'Task 2: Circle Mission Ideal vs Noisy', 'NumberTitle', 'off', 'Visible', vis_str);
    tl17 = tiledlayout(f17, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    th_c        = linspace(0, 2*pi, 80);
    t2_keys     = {'Circle', 'Circle_Noisy'};
    t2_cond_lbl = {'Ideal (No Noise)', '12-Ch White Noise'};
    for row = 1:2
        s_row = sC.(t2_keys{row});
        ax_xy = nexttile(tl17); hold(ax_xy, 'on');
        plot(ax_xy, 1.5*cos(th_c), 1.5*sin(th_c), 'k--', 'LineWidth', 1.3, 'DisplayName', 'Ref (R=1.5m)');
        for ic = 1:4
            sd_t2 = s_row.(cnames{ic}).sim;
            lw = 1.55; if ic == 3, lw = 1.75; elseif ic == 4, lw = 1.70; end
            plot(ax_xy, sd_t2.x_true(:, 1), sd_t2.x_true(:, 2), c_sty{ic}, 'Color', c_cols{ic}, 'LineWidth', lw, ...
                'DisplayName', sprintf('%s (%.2fs)', dnames{ic}, sd_t2.t_complete));
        end
        axis(ax_xy, 'equal');
        xlim(ax_xy, [-2.05, 2.05]); ylim(ax_xy, [-2.05, 2.05]);
        if row == 2, xlabel(ax_xy, 'X (m)'); end
        ylabel(ax_xy, 'Y (m)');
        title(ax_xy, ['Circular Path (X–Y) — ' t2_cond_lbl{row}]);
        lg_xy = legend(ax_xy, 'Location', 'southoutside', 'NumColumns', 2);
        lg_xy.FontSize = 7.2; lg_xy.ItemTokenSize = [12, 8];
        hold(ax_xy, 'off');

        ax_z = nexttile(tl17); hold(ax_z, 'on');
        for ic = 1:4
            sd_t2 = s_row.(cnames{ic}).sim;
            lw = 1.55; if ic == 3, lw = 1.75; elseif ic == 4, lw = 1.70; end
            plot(ax_z, sd_t2.t, sd_t2.x_true(:, 3), c_sty{ic}, 'Color', c_cols{ic}, 'LineWidth', lw, ...
                'DisplayName', sprintf('%s (%.2fs, %.0fJ)', dnames{ic}, sd_t2.t_complete, sd_t2.energy.E_elec_J));
        end
        yline(ax_z, 2.0, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Target Z = 2.0 m');
        xlim(ax_z, [0, 24.0]); ylim(ax_z, [-0.1, 2.55]);
        if row == 2, xlabel(ax_z, 'Time (s)'); end
        ylabel(ax_z, 'Altitude Z (m)');
        title(ax_z, ['Altitude Z (m) — ' t2_cond_lbl{row}]);
        lg_z = legend(ax_z, 'Location', 'southoutside', 'NumColumns', 2);
        lg_z.FontSize = 7.0; lg_z.ItemTokenSize = [12, 8];
        hold(ax_z, 'off');
    end

    title(tl17, 'Task 2 Round-Trip Circle (Z = 2.0 m, R = 1.5 m): 4 Controllers — Ideal vs 12-Ch Noise');
    fpath = fullfile(fig_dir, 'Fig_Task2_Circle_Flight_Comparison.png');
    apply_thesis_style(f17, 19.5, 14.8, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f17); end

    %% 18. Task 2: 2x2 Minimalist 3D Round-Trip Snapshot (LQG | LQI | Fuzzy PD + LPF | MPC)
    sd_c_grid = {sC.Circle.LQG.sim, sC.Circle.LQI.sim, sC.Circle.Fuzzy_PD.sim, sC.Circle.MPC.sim};
    fpath     = fullfile(fig_dir, 'Fig_Task2_Circle_3D_4Controllers.png');
    f18       = animate_tricopter_3d(sd_c_grid, p, struct('snapshot', true, 'shared_bounds', true, ...
        'visible', vis_str, 'save_path', fpath, 'fig_title', 'Task 2 Circle Mission (Z = 2.0 m): Return-to-Origin 3D (4 Controllers)'));
    files{end + 1} = fpath;
    if ~show_on_screen, close(f18); end

    %% 19-21. Dedicated MPC Thesis Figures (r = [1, 1, 1, 0.5], t_step = 1.0 s, Ideal)
    [sd_mpc, m_mpc] = run_mpc_sim('thesis', false);
    figs_mpc  = plot_tricopter_results(sd_mpc, p, 'MPC (Offset-Free Constrained QP)', base_opts);
    % Keep legends clear of the initial transient around t = 1.0 s
    lg_m2 = findall(figs_mpc(2), 'Type', 'Legend');
    for li = 1:numel(lg_m2)
        if strcmpi(lg_m2(li).Location, 'best') || contains(lg_m2(li).Location, 'west')
            lg_m2(li).Location = 'northeast';
        end
    end
    lg_m3 = findall(figs_mpc(3), 'Type', 'Legend');
    for li = 1:numel(lg_m3)
        lg_m3(li).Location   = 'northeast';
        lg_m3(li).NumColumns = 2;
    end
    mpc_names = {'Fig_MPC_1_Trajectory.png', 'Fig_MPC_2_Attitude.png', 'Fig_MPC_3_Controls.png'};
    mpc_sizes = [16.0 9.5; 16.0 11.0; 16.0 12.2];
    for k = 1:3
        fpath = fullfile(fig_dir, mpc_names{k});
        apply_thesis_style(figs_mpc(k), mpc_sizes(k, 1), mpc_sizes(k, 2), fpath);
        files{end + 1} = fpath; %#ok<AGROW>
        if ~show_on_screen, close(figs_mpc(k)); end
    end

    %% 22. Dedicated MPC Constraint Handling Under Extreme Saturation (r = [0, 0, 15, 5])
    [sd_lqg_sat, ~]         = run_lqg_sim('saturation', false);
    [sd_mpc_sat, m_mpc_sat] = run_mpc_sim('saturation', false);

    f_msat  = figure('Name', 'MPC Constraint Handling Under Saturation', 'NumberTitle', 'off', 'Visible', vis_str);
    tl_msat = tiledlayout(f_msat, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax_ms1 = nexttile(tl_msat); hold(ax_ms1, 'on');
    plot(ax_ms1, sd_aw_on.t,   sd_aw_on.x_ref(:, 3),   ':',  'Color', pal.black,  'LineWidth', 1.3, 'DisplayName', 'Ref Z = 15 m');
    plot(ax_ms1, sd_lqg_sat.t, sd_lqg_sat.x_true(:, 3),'-.', 'Color', pal.blue,   'LineWidth', 1.5, 'DisplayName', 'LQG (Clipped)');
    plot(ax_ms1, sd_aw_on.t,   sd_aw_on.x_true(:, 3),  '-',  'Color', pal.red,    'LineWidth', 1.6, 'DisplayName', 'LQI (Back-Calc AW)');
    plot(ax_ms1, sd_mpc_sat.t, sd_mpc_sat.x_true(:, 3),'--', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', 'MPC (Constrained QP)');
    ylabel(ax_ms1, 'Altitude Z (m)');
    title(ax_ms1, 'Altitude Tracking During Extreme Saturation Step (r = [0, 0, 15 m, 5 rad])');
    legend(ax_ms1, 'Location', 'southeast', 'NumColumns', 2); hold(ax_ms1, 'off');

    ax_ms2 = nexttile(tl_msat); hold(ax_ms2, 'on');
    plot(ax_ms2, sd_aw_on.t,   sd_aw_on.u_sat(:, 1),   '-',  'Color', pal.red,    'LineWidth', 1.6, 'DisplayName', '\DeltaT_{sat} (LQI Back-Calc AW)');
    plot(ax_ms2, sd_mpc_sat.t, sd_mpc_sat.u_sat(:, 1), '--', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', '\DeltaT_{QP} (MPC Hard Bound)');
    yline(ax_ms2, p.u_max(1), ':', 'Color', pal.gray, 'LineWidth', 1.2, 'DisplayName', 'Hard Limit (\pm15 N)');
    yline(ax_ms2, p.u_min(1), ':', 'Color', pal.gray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    ylim(ax_ms2, [-17.5, 17.5]);
    ylabel(ax_ms2, 'Thrust \DeltaT (N)');
    title(ax_ms2, 'Applied Thrust Perturbation Respecting Hard Actuator Bounds');
    legend(ax_ms2, 'Location', 'northeast'); hold(ax_ms2, 'off');

    ax_ms3 = nexttile(tl_msat); hold(ax_ms3, 'on');
    plot(ax_ms3, sd_lqg_sat.t, rad2deg(sd_lqg_sat.x_true(:, 5)), '-.', 'Color', pal.blue,   'LineWidth', 1.5, 'DisplayName', sprintf('LQG (|\\theta|_{max}=%.1f deg)', rad2deg(max(abs(sd_lqg_sat.x_true(:, 5))))));
    plot(ax_ms3, sd_aw_on.t,   rad2deg(sd_aw_on.x_true(:, 5)),   '-',  'Color', pal.red,    'LineWidth', 1.6, 'DisplayName', sprintf('LQI AW (|\\theta|_{max}=%.1f deg)', rad2deg(max(abs(sd_aw_on.x_true(:, 5))))));
    plot(ax_ms3, sd_mpc_sat.t, rad2deg(sd_mpc_sat.x_true(:, 5)), '--', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', sprintf('MPC QP (|\\theta|_{max}=%.1f deg)', rad2deg(max(abs(sd_mpc_sat.x_true(:, 5))))));
    yline(ax_ms3,  20, ':', 'Color', pal.orange, 'LineWidth', 1.1, 'DisplayName', 'MPC Soft Tilt Limit (\pm20 deg)');
    yline(ax_ms3, -20, ':', 'Color', pal.orange, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    xlabel(ax_ms3, 'Time (s)');
    ylabel(ax_ms3, 'Pitch \theta (deg)');
    title(ax_ms3, 'Pitch Envelope Protection Under Simultaneous Yaw = 5 rad & Full Thrust');
    legend(ax_ms3, 'Location', 'southeast', 'NumColumns', 2); hold(ax_ms3, 'off');

    linkaxes([ax_ms1, ax_ms2, ax_ms3], 'x'); xlim(ax_ms1, [0, 10.0]);
    title(tl_msat, 'Constraint Handling & Anti-Windup Comparison: LQG vs LQI AW vs MPC');
    fpath = fullfile(fig_dir, 'Fig_MPC_4_Saturation_Comparison.png');
    apply_thesis_style(f_msat, 16.5, 13.6, fpath);
    files{end + 1} = fpath;
    if ~show_on_screen, close(f_msat); end

    %% Print Summary & Return
    fprintf('\n======================================================================\n');
    fprintf('EXPORTED %d ENGLISH FIGURES (300 DPI) TO: %s\n', numel(files), fig_dir);
    fprintf('======================================================================\n');
    for i = 1:numel(files)
        [~, nm, ext] = fileparts(files{i});
        fprintf('  [%2d] %s%s\n', i, nm, ext);
    end

    summary.files        = files;
    summary.fig_dir      = fig_dir;
    summary.bench        = res_bench;
    summary.m_lqg        = m_lqg;
    summary.m_lqi        = m_lqi;
    summary.m_fuzzy_id   = m_f0;
    summary.m_fuzzy_nz   = m_fn;
    summary.m_fuzzy_lpf  = m_fn_lpf;
    summary.m_fuzzy_sp   = m_f_sp;
    summary.m_aw_off     = m_aw_off;
    summary.m_aw_on      = m_aw_on;
    summary.m_lqg_dist   = m_lqg_dist;
    summary.m_lqi_dist   = m_lqi_dist;
    summary.m_mpc_dist   = m_mpc_dist;
    summary.m_lqi_yaw90  = m_lqi_y90;
    summary.m_mpc_yaw90  = m_mpc_y90;
    summary.m_mpc        = m_mpc;
    summary.m_mpc_sat    = m_mpc_sat;
end

function sd = run_step_z_noisy(mdl_name, plant, p)
    ensure_fresh_models(mdl_name);
    [ref_traj, ~] = generate_reference_trajectory('step', p.ts, p.T_sim, ...
        struct('t_step', 1.0, 'r_step', [0; 0; 1; 0]));
    simIn = Simulink.SimulationInput(mdl_name);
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
        'T_sim',       p.T_sim, ...
        'ref_traj',    ref_traj, ...
        'mission_cfg', zeros(10, 1), ...
        't_dist',      5.0, ...
        'd_ext',       zeros(4, 1), ...
        'x0',          zeros(12, 1), ...
        'noise_cov',   (p.sig_meas.^2) * p.ts, ...
        'p_nl',        p.nl_vec, ...
        'w_hover',     p.w_hover, ...
        'alpha_trim',  p.alpha_trim, ...
        'alpha_max',   p.alpha_max, ...
        'tau_motor',   p.tau_motor, ...
        'tau_servo',   p.tau_servo, ...
        'p_kcomp',     [p.g; p.F_hover_tail; p.m; p.ts]);
    if strcmp(mdl_name, 'Tricopter_LQI')
        c = design_lqi(plant, p);
        vars.K_x = c.K_x; vars.K_i = c.K_i; vars.K_aw = c.K_aw;
        vars.A_kalman = c.A_kalman; vars.L_pred = c.L_pred;
    elseif strcmp(mdl_name, 'Tricopter_MPC')
        c = design_mpc(plant, p);
        vars.T_mpc = c.T_mpc;
        vars.A_kal_obs = c.A_kal_obs; vars.B_obs = c.B_obs; vars.L_pred_obs = c.L_pred_obs;
        vars.K_inf = c.K_inf; vars.Linv = c.Linv; vars.f_qp = c.f_qp;
        vars.A_ineq = c.A_ineq; vars.b_const = c.b_const;
        vars.B_dx = c.B_dx; vars.B_uss = c.B_uss; vars.B_uprev = c.B_uprev;
        vars.B_attss = c.B_attss; vars.p_mpc_eq = c.p_mpc_eq;
    else
        c = design_lqg(plant, p);
        vars.K_lqr = c.K_lqr; vars.M_ref = c.M_ref;
        vars.A_kalman = c.A_kalman; vars.L_pred = c.L_pred;
    end
    fn = fieldnames(vars);
    for i = 1:numel(fn)
        simIn = simIn.setVariable(fn{i}, vars.(fn{i}));
    end
    out = sim(simIn);
    t = out.x_true.Time(:);
    n_t = numel(t);
    sd.t = t;
    sd.x_true = squeeze(out.x_true.Data);
    if size(sd.x_true, 1) ~= n_t && size(sd.x_true, 2) == n_t, sd.x_true = sd.x_true.'; end
    sd.u_sat = squeeze(out.u_sat.Data);
    if size(sd.u_sat, 1) ~= n_t && size(sd.u_sat, 2) == n_t, sd.u_sat = sd.u_sat.'; end
end
