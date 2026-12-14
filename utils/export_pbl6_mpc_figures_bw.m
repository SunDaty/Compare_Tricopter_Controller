function out_files = export_pbl6_mpc_figures_bw(show_on_screen)
% EXPORT_PBL6_MPC_FIGURES_BW Export monochrome IEEE 300-DPI English figures for PBL6 MPC Section 3.7.4.
%
% Signals are differentiated strictly by line style (-, --, -., :) and line weight
% using neutral black/dark-gray tones so all curves remain distinct in pure B&W print.

    if nargin < 1 || isempty(show_on_screen)
        show_on_screen = false;
    end

    proj_root = setup_project();
    out_dir   = fullfile(proj_root, 'figures', 'pbl6_en');
    if ~isfolder(out_dir)
        mkdir(out_dir);
    end

    vis_str = 'off';
    if show_on_screen
        vis_str = 'on';
    end

    p = tricopter_params();

    % Neutral monochrome ink hierarchy (distinguished primarily by line style)
    k0 = [0.00 0.00 0.00];  % Pure black
    k2 = [0.22 0.22 0.22];  % Charcoal
    k3 = [0.35 0.35 0.35];  % Dark gray
    k4 = [0.45 0.45 0.45];  % Medium-dark gray

    %% 1. Run MPC Thesis Step Scenario: r = [1, 1, 1, 0.5], t_step = 1.0 s, T_sim = 10 s
    [sd_mpc, m_mpc, ctrl_mpc] = run_mpc_sim('thesis', false);
    fprintf('\n=== MPC Thesis Step Metrics ===\n');
    for ch = 1:4
        mc = m_mpc.channels(ch);
        fprintf('  %-10s: tr=%.2f s, ts=%.2f s, POT=%.2f %%, ess=%.4f\n', ...
            mc.name, mc.rise_time_s, mc.settling_time_s, mc.overshoot_pct, mc.steady_state_err);
    end
    fprintf('  3D RMSE = %.4f m | |alpha|_max = %.2f deg | E_elec = %.1f J (%.2f mAh) | P_avg = %.1f W (Peak %.1f W)\n', ...
        m_mpc.rmse_3d, rad2deg(max(abs(sd_mpc.alpha_actual))), ...
        sd_mpc.energy.E_elec_J, sd_mpc.energy.E_elec_mAh, sd_mpc.energy.P_avg_W, sd_mpc.energy.P_peak_W);
    fprintf('  Unconstrained Margins: ||S_in||_inf = %.2f dB, ||T_in||_inf = %.2f dB\n', ...
        ctrl_mpc.margins.S_inf_dB, ctrl_mpc.margins.T_inf_dB);

    %% Fig 3.5: Trajectory Tracking (16 x 9.2 cm)
    f1 = figure('Name', 'Fig 3.5 MPC Trajectory BW', 'NumberTitle', 'off', 'Visible', vis_str);
    ax1 = axes(f1); hold(ax1, 'on');
    plot(ax1, sd_mpc.t, sd_mpc.x_ref(:, 1),  ':',  'Color', k0, 'LineWidth', 1.1, 'DisplayName', 'Reference (x, y, z)');
    plot(ax1, sd_mpc.t, sd_mpc.x_true(:, 1), '-',  'Color', k0, 'LineWidth', 1.5, 'DisplayName', 'x (m)');
    plot(ax1, sd_mpc.t, sd_mpc.x_true(:, 2), '--', 'Color', k2, 'LineWidth', 1.4, 'DisplayName', 'y (m)');
    plot(ax1, sd_mpc.t, sd_mpc.x_true(:, 3), '-.', 'Color', k4, 'LineWidth', 1.4, 'DisplayName', 'z (m)');
    xlim(ax1, [0, 10]); ylim(ax1, [-0.08, 1.15]);
    xlabel(ax1, 'Time (s)');
    ylabel(ax1, 'Position (m)');
    legend(ax1, 'Location', 'southeast');
    hold(ax1, 'off');
    fp1 = fullfile(out_dir, 'fig_3_5_mpc_trajectory_bw.png');
    apply_bw_style(f1, 16.0, 9.2, fp1);
    if ~show_on_screen, close(f1); end

    %% Fig 3.6: Attitude Angles (16 x 10.5 cm, 2x1)
    f2  = figure('Name', 'Fig 3.6 MPC Attitude BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl2 = tiledlayout(f2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax2_1 = nexttile(tl2); hold(ax2_1, 'on');
    plot(ax2_1, sd_mpc.t, rad2deg(sd_mpc.x_true(:, 4)), '-',  'Color', k0, 'LineWidth', 1.5, 'DisplayName', 'Roll (\phi)');
    plot(ax2_1, sd_mpc.t, rad2deg(sd_mpc.x_true(:, 5)), '--', 'Color', k3, 'LineWidth', 1.4, 'DisplayName', 'Pitch (\theta)');
    yline(ax2_1, 0, ':', 'Color', k4, 'LineWidth', 1.0, 'DisplayName', 'Reference (0\circ)');
    xlim(ax2_1, [0, 10]);
    att_rp_max = max(2.0, max(abs(rad2deg(sd_mpc.x_true(:, 4:5))), [], 'all') * 1.18);
    ylim(ax2_1, [-att_rp_max, att_rp_max]);
    ylabel(ax2_1, 'Angle (deg)');
    title(ax2_1, '(a) Roll and Pitch');
    legend(ax2_1, 'Location', 'northeast', 'NumColumns', 3);
    hold(ax2_1, 'off');

    ax2_2 = nexttile(tl2); hold(ax2_2, 'on');
    plot(ax2_2, sd_mpc.t, rad2deg(sd_mpc.x_ref(:, 4)),  '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Reference (\psi_{ref})');
    plot(ax2_2, sd_mpc.t, rad2deg(sd_mpc.x_true(:, 6)), '-',  'Color', k0, 'LineWidth', 1.5, 'DisplayName', 'Yaw (\psi)');
    xlim(ax2_2, [0, 10]); ylim(ax2_2, [-2.5, 34.0]);
    xlabel(ax2_2, 'Time (s)');
    ylabel(ax2_2, 'Yaw (deg)');
    title(ax2_2, '(b) Yaw');
    legend(ax2_2, 'Location', 'southeast');
    hold(ax2_2, 'off');

    linkaxes([ax2_1, ax2_2], 'x');
    fp2 = fullfile(out_dir, 'fig_3_6_mpc_attitude_bw.png');
    apply_bw_style(f2, 16.0, 10.5, fp2);
    if ~show_on_screen, close(f2); end

    %% Fig 3.7: Control Inputs (16 x 12.0 cm, 3x1, Anti-Squashing Rule)
    f3  = figure('Name', 'Fig 3.7 MPC Controls BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl3 = tiledlayout(f3, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Row 1: Delta T
    ax3_1 = nexttile(tl3); hold(ax3_1, 'on');
    sat_T  = max(abs(sd_mpc.u_raw(:, 1) - sd_mpc.u_sat(:, 1))) > 1e-4;
    near_T = max(abs(sd_mpc.u_sat(:, 1))) >= 0.70 * min(abs(p.u_min(1)), abs(p.u_max(1)));
    plot(ax3_1, sd_mpc.t, sd_mpc.u_sat(:, 1), '-', 'Color', k0, 'LineWidth', 1.5, 'DisplayName', '\DeltaT');
    if sat_T || near_T
        plot(ax3_1, sd_mpc.t, sd_mpc.u_raw(:, 1), '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', '\DeltaT_{raw}');
        yline(ax3_1, p.u_max(1), ':', 'Color', k4, 'LineWidth', 1.0, 'DisplayName', 'Limits (\pm15 N)');
        yline(ax3_1, p.u_min(1), ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    end
    ylabel(ax3_1, '\DeltaT (N)');
    title(ax3_1, '(a) Thrust Perturbation');
    legend(ax3_1, 'Location', 'northeast');
    hold(ax3_1, 'off');

    % Row 2: Roll Mx & Pitch My
    ax3_2 = nexttile(tl3); hold(ax3_2, 'on');
    sat_M  = max(abs(sd_mpc.u_raw(:, 2:3) - sd_mpc.u_sat(:, 2:3)), [], 'all') > 1e-4;
    near_M = max(abs(sd_mpc.u_sat(:, 2:3)), [], 'all') >= 0.70 * max(abs(p.u_max(2:3)));
    plot(ax3_2, sd_mpc.t, sd_mpc.u_sat(:, 2), '-',  'Color', k0, 'LineWidth', 1.5, 'DisplayName', 'M_x (Roll)');
    plot(ax3_2, sd_mpc.t, sd_mpc.u_sat(:, 3), '--', 'Color', k3, 'LineWidth', 1.4, 'DisplayName', 'M_y (Pitch)');
    if sat_M || near_M
        plot(ax3_2, sd_mpc.t, sd_mpc.u_raw(:, 2), '-.', 'Color', k4, 'LineWidth', 1.1, 'DisplayName', 'M_{x,raw}');
        yline(ax3_2, p.u_max(2), ':', 'Color', k4, 'LineWidth', 1.0, 'DisplayName', 'Limits (\pm1.5 N\cdotm)');
        yline(ax3_2, p.u_min(2), ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    end
    ylabel(ax3_2, 'Torque (N\cdotm)');
    title(ax3_2, '(b) Roll and Pitch Torques');
    legend(ax3_2, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax3_2, 'off');

    % Row 3: Tail servo Delta alpha
    ax3_3 = nexttile(tl3); hold(ax3_3, 'on');
    sat_A  = max(abs(sd_mpc.u_raw(:, 4) - sd_mpc.u_sat(:, 4))) > 1e-4;
    near_A = max(abs(sd_mpc.u_sat(:, 4))) >= 0.70 * p.u_max(4);
    plot(ax3_3, sd_mpc.t, rad2deg(sd_mpc.u_sat(:, 4)), '-', 'Color', k0, 'LineWidth', 1.5, 'DisplayName', '\Delta\alpha');
    if sat_A || near_A
        plot(ax3_3, sd_mpc.t, rad2deg(sd_mpc.u_raw(:, 4)), '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', '\Delta\alpha_{raw}');
        yline(ax3_3,  rad2deg(p.u_max(4)), ':', 'Color', k4, 'LineWidth', 1.0, 'DisplayName', 'Limits (\pm30\circ)');
        yline(ax3_3, -rad2deg(p.u_max(4)), ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    end
    xlabel(ax3_3, 'Time (s)');
    ylabel(ax3_3, '\Delta\alpha (deg)');
    title(ax3_3, '(c) Tail Servo Tilt (Yaw Control)');
    legend(ax3_3, 'Location', 'northeast');
    hold(ax3_3, 'off');

    linkaxes([ax3_1, ax3_2, ax3_3], 'x'); xlim(ax3_1, [0, 10]);
    fp3 = fullfile(out_dir, 'fig_3_7_mpc_controls_bw.png');
    apply_bw_style(f3, 16.0, 12.0, fp3);
    if ~show_on_screen, close(f3); end

    %% 2. Run Extreme Saturation Comparison: r = [0, 0, 15, 5], T_sim = 15 s
    [sd_lqg_sat, m_lqg_sat] = run_lqg_sim('saturation', false);
    [sd_lqi_sat, m_lqi_sat] = run_lqi_sim('saturation', false);
    [sd_mpc_sat, m_mpc_sat] = run_mpc_sim('saturation', false);

    fprintf('\n=== Saturation Scenario Metrics [0, 0, 15, 5] (T=15 s) ===\n');
    sat_list = {sd_lqg_sat, m_lqg_sat, 'LQG'; sd_lqi_sat, m_lqi_sat, 'LQI AW'; sd_mpc_sat, m_mpc_sat, 'MPC QP'};
    for si = 1:3
        sd_s = sat_list{si, 1};
        m_s  = sat_list{si, 2};
        nm_s = sat_list{si, 3};
        fprintf('  %-8s: Z ts=%.2f s, POT=%.2f %%, ess=%.4f m, |phi|_max=%.2f deg, |theta|_max=%.2f deg, E_elec=%.1f J\n', ...
            nm_s, m_s.channels(3).settling_time_s, m_s.channels(3).overshoot_pct, m_s.channels(3).steady_state_err, ...
            rad2deg(max(abs(sd_s.x_true(:, 4)))), rad2deg(max(abs(sd_s.x_true(:, 5)))), sd_s.energy.E_elec_J);
    end

    %% Fig 3.8: Extreme Saturation Comparison (16 x 12.5 cm, 3x1 on [0, 10] s)
    f4  = figure('Name', 'Fig 3.8 MPC Saturation BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl4 = tiledlayout(f4, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax4_1 = nexttile(tl4); hold(ax4_1, 'on');
    plot(ax4_1, sd_lqi_sat.t, sd_lqi_sat.x_ref(:, 3),  ':',  'Color', k4, 'LineWidth', 1.1, 'DisplayName', 'Reference (15 m)');
    plot(ax4_1, sd_lqg_sat.t, sd_lqg_sat.x_true(:, 3), '-.', 'Color', k3, 'LineWidth', 1.3, 'DisplayName', 'LQG (Clipped)');
    plot(ax4_1, sd_lqi_sat.t, sd_lqi_sat.x_true(:, 3), '--', 'Color', k2, 'LineWidth', 1.4, 'DisplayName', 'LQI (Back-Calc AW)');
    plot(ax4_1, sd_mpc_sat.t, sd_mpc_sat.x_true(:, 3), '-',  'Color', k0, 'LineWidth', 1.6, 'DisplayName', 'MPC (Constrained QP)');
    ylim(ax4_1, [-0.5, 16.5]);
    ylabel(ax4_1, 'Altitude Z (m)');
    title(ax4_1, '(a) Altitude Tracking');
    legend(ax4_1, 'Location', 'southeast', 'NumColumns', 2);
    hold(ax4_1, 'off');

    ax4_2 = nexttile(tl4); hold(ax4_2, 'on');
    plot(ax4_2, sd_lqi_sat.t, sd_lqi_sat.u_sat(:, 1), '--', 'Color', k2, 'LineWidth', 1.4, 'DisplayName', 'LQI (Back-Calc AW)');
    plot(ax4_2, sd_mpc_sat.t, sd_mpc_sat.u_sat(:, 1), '-',  'Color', k0, 'LineWidth', 1.6, 'DisplayName', 'MPC (Constrained QP)');
    yline(ax4_2, p.u_max(1), ':', 'Color', k4, 'LineWidth', 1.1, 'DisplayName', 'Hard Limit (\pm15 N)');
    yline(ax4_2, p.u_min(1), ':', 'Color', k4, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    ylim(ax4_2, [-17.5, 17.5]);
    ylabel(ax4_2, '\DeltaT (N)');
    title(ax4_2, '(b) Applied Thrust Perturbation');
    legend(ax4_2, 'Location', 'northeast');
    hold(ax4_2, 'off');

    ax4_3 = nexttile(tl4); hold(ax4_3, 'on');
    plot(ax4_3, sd_lqg_sat.t, rad2deg(sd_lqg_sat.x_true(:, 5)), '-.', 'Color', k3, 'LineWidth', 1.3, ...
        'DisplayName', sprintf('LQG (|\\theta|_{max}=%.1f\\circ)', rad2deg(max(abs(sd_lqg_sat.x_true(:, 5))))));
    plot(ax4_3, sd_lqi_sat.t, rad2deg(sd_lqi_sat.x_true(:, 5)), '--', 'Color', k2, 'LineWidth', 1.4, ...
        'DisplayName', sprintf('LQI AW (|\\theta|_{max}=%.1f\\circ)', rad2deg(max(abs(sd_lqi_sat.x_true(:, 5))))));
    plot(ax4_3, sd_mpc_sat.t, rad2deg(sd_mpc_sat.x_true(:, 5)), '-',  'Color', k0, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('MPC QP (|\\theta|_{max}=%.1f\\circ)', rad2deg(max(abs(sd_mpc_sat.x_true(:, 5))))));
    yline(ax4_3,  20, ':', 'Color', k4, 'LineWidth', 1.1, 'DisplayName', 'Soft Limit (\pm20\circ)');
    yline(ax4_3, -20, ':', 'Color', k4, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    xlabel(ax4_3, 'Time (s)');
    ylabel(ax4_3, 'Pitch \theta (deg)');
    title(ax4_3, '(c) Pitch Envelope Protection');
    legend(ax4_3, 'Location', 'southeast', 'NumColumns', 2);
    hold(ax4_3, 'off');

    linkaxes([ax4_1, ax4_2, ax4_3], 'x'); xlim(ax4_1, [0, 10.0]);
    fp4 = fullfile(out_dir, 'fig_3_8_mpc_saturation_bw.png');
    apply_bw_style(f4, 16.0, 12.5, fp4);
    if ~show_on_screen, close(f4); end

    out_files = {fp1, fp2, fp3, fp4};
    fprintf('\nExported %d monochrome MPC figures to %s\n', numel(out_files), out_dir);

    %% 3. Run Additional MPC Scenarios for Table 3.2 Verification
    run_mpc_sim('thesis', false, struct('noise_enable', 1));
    run_mpc_sim('disturbance', false);
    run_mpc_sim('yaw90', false);
    run_mpc_sim('circle', false);
end

function apply_bw_style(fig, width_cm, height_cm, save_path)
    font_name = 'Times New Roman';
    if isprop(fig, 'Theme')
        try theme(fig, 'light'); catch, try fig.Theme = 'light'; catch, end, end
    end
    set(fig, ...
        'Color', 'w', 'InvertHardcopy', 'off', ...
        'Units', 'centimeters', 'Position', [2.0, 2.0, width_cm, height_cm], ...
        'PaperUnits', 'centimeters', 'PaperSize', [width_cm, height_cm], ...
        'PaperPosition', [0, 0, width_cm, height_cm]);

    axs = findall(fig, 'Type', 'axes');
    for i = 1:numel(axs)
        ax = axs(i);
        set(ax, ...
            'Color', 'w', 'XColor', [0 0 0], 'YColor', [0 0 0], 'ZColor', [0 0 0], ...
            'FontName', font_name, 'FontSize', 10.5, 'LineWidth', 0.8, ...
            'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', ...
            'GridAlpha', 0.20, 'GridColor', [0.35 0.35 0.35], 'TickDir', 'in');
        if ~isempty(ax.Title)
            set(ax.Title,  'FontName', font_name, 'FontSize', 10.5, 'FontWeight', 'bold', 'Color', [0 0 0]);
        end
        if ~isempty(ax.XLabel)
            set(ax.XLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0 0 0]);
        end
        if ~isempty(ax.YLabel)
            set(ax.YLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0 0 0]);
        end
    end

    legs = findall(fig, 'Type', 'legend');
    for i = 1:numel(legs)
        set(legs(i), ...
            'FontName', font_name, 'FontSize', 9.0, ...
            'Box', 'on', 'TextColor', [0 0 0], ...
            'EdgeColor', [0.45 0.45 0.45], 'Color', [1 1 1]);
    end

    exportgraphics(fig, save_path, 'Resolution', 300, 'BackgroundColor', 'white');
end
