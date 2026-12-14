function figs = plot_tricopter_results(sim_data, p, title_prefix, opts)
% PLOT_TRICOPTER_RESULTS Generate thesis-ready grouped figures (or diagnostic figures).
%
% Implements shared-reference grouping (XYZ merged when common ref; Roll/Pitch/Yaw
% merged when psi_ref == 0), shared-unit actuator grouping (3x1), anti-squashing
% Y-limits, and clean Fuzzy PD plotting without Kalman artifacts.
%
% Usage:
%   figs = plot_tricopter_results(sim_data, p, 'LQI (thesis)');
%   figs = plot_tricopter_results(sim_data, p, 'Fuzzy PD', struct('lang','vi','save_dir','figures'));

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end
    if nargin < 3 || isempty(title_prefix)
        title_prefix = 'Tricopter';
    end
    if nargin < 4 || isempty(opts)
        opts = struct();
    end

    opts = parse_opts(opts);
    pal  = apply_thesis_style();
    lbl  = get_labels(opts.lang, opts.angle_unit);

    t      = sim_data.t;
    x_ref  = sim_data.x_ref;
    x_true = sim_data.x_true;
    u_sat  = sim_data.u_sat;
    u_raw  = sim_data.u_raw;

    has_kalman = isfield(sim_data, 'has_kalman') && sim_data.has_kalman && ...
                 isfield(sim_data, 'x_hat') && ~isempty(sim_data.x_hat);
    is_full_xyz = isfield(sim_data, 'track_idx') && isequal(sim_data.track_idx, [1, 2, 3, 6]);

    figs = gobjects(0);

    if is_full_xyz
        %% 1. Trajectory Tracking (XYZ grouped when common ref)
        f1 = figure('Name', [title_prefix ' - ' lbl.fig_traj], 'NumberTitle', 'off', 'Visible', opts.visible);
        same_xyz_ref = max(abs(x_ref(:, 1) - x_ref(:, 2))) < 1e-6 && ...
                       max(abs(x_ref(:, 1) - x_ref(:, 3))) < 1e-6;
        ref_amps            = max(abs(x_ref(:, 1:3)), [], 1);
        nz_amps             = ref_amps(ref_amps > 1e-6);
        amp_ratio           = max(ref_amps) / max(1e-6, min([nz_amps, Inf]));
        is_mixed_zero_large = any(ref_amps <= 1e-6) && max(ref_amps) > 3.0;

        if same_xyz_ref
            ax = axes(f1); %#ok<LAXES>
            hold(ax, 'on');
            plot(ax, t, x_ref(:, 1),  '--', 'Color', pal.black, 'LineWidth', 1.5);
            plot(ax, t, x_true(:, 1), '-',  'Color', pal.blue,  'LineWidth', 1.7);
            plot(ax, t, x_true(:, 2), '-.', 'Color', pal.green, 'LineWidth', 1.7);
            plot(ax, t, x_true(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.8);
            xlabel(ax, lbl.time);
            ylabel(ax, lbl.pos_m);
            title(ax, [title_prefix ' — ' lbl.traj_xyz]);
            legend(ax, {lbl.ref_common, 'x (m)', 'y (m)', 'z (m)'}, 'Location', 'best');
            xlim(ax, [t(1), t(end)]);
            pad_ylim(ax, [x_ref(:, 1); x_true(:, 1); x_true(:, 2); x_true(:, 3)]);
            hold(ax, 'off');
        elseif ~is_mixed_zero_large && amp_ratio <= 4.0
            ax = axes(f1); %#ok<LAXES>
            hold(ax, 'on');
            plot(ax, t, x_true(:, 1), '-',  'Color', pal.blue,  'LineWidth', 1.7, 'DisplayName', 'x (m)');
            plot(ax, t, x_true(:, 2), '-.', 'Color', pal.green, 'LineWidth', 1.7, 'DisplayName', 'y (m)');
            plot(ax, t, x_true(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.8, 'DisplayName', 'z (m)');
            ref_tags = {'x_{ref}', 'y_{ref}', 'z_{ref}'};
            ref_cols = {pal.blue, pal.green, pal.red};
            for c = 1:3
                if ref_amps(c) > 1e-6
                    plot(ax, t, x_ref(:, c), '--', 'Color', ref_cols{c}, 'LineWidth', 1.2, 'DisplayName', ref_tags{c});
                end
            end
            xlabel(ax, lbl.time);
            ylabel(ax, lbl.pos_m);
            title(ax, [title_prefix ' — ' lbl.traj_xyz]);
            legend(ax, 'Location', 'best');
            xlim(ax, [t(1), t(end)]);
            pad_ylim(ax, [x_true(:, 1:3); x_ref(:, 1:3)]);
            hold(ax, 'off');
        else
            % Large amplitude separation (e.g. saturation scenario r = [0, 0, 15])
            tl = tiledlayout(f1, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
            ax1 = nexttile(tl); hold(ax1, 'on');
            plot(ax1, t, x_true(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.8, 'DisplayName', 'z (m)');
            plot(ax1, t, x_ref(:, 3),  '--', 'Color', pal.black, 'LineWidth', 1.4, 'DisplayName', 'z_{ref}');
            ylabel(ax1, 'Z (m)'); title(ax1, lbl.alt_z);
            legend(ax1, 'Location', 'best');
            pad_ylim(ax1, [x_true(:, 3); x_ref(:, 3)]); hold(ax1, 'off');

            ax2 = nexttile(tl); hold(ax2, 'on');
            plot(ax2, t, x_true(:, 1), '-',  'Color', pal.blue,  'LineWidth', 1.6, 'DisplayName', 'x (m)');
            plot(ax2, t, x_true(:, 2), '-.', 'Color', pal.green, 'LineWidth', 1.6, 'DisplayName', 'y (m)');
            yline(ax2, 0, '--', 'Color', pal.black, 'LineWidth', 1.1, 'DisplayName', 'x_{ref}, y_{ref} = 0');
            xlabel(ax2, lbl.time); ylabel(ax2, 'X, Y (m)');
            legend(ax2, 'Location', 'best');
            pad_ylim(ax2, x_true(:, 1:2)); hold(ax2, 'off');

            linkaxes([ax1, ax2], 'x'); xlim(ax1, [t(1), t(end)]);
            title(tl, [title_prefix ' — ' lbl.traj_xyz]);
        end
        if opts.mark_dist && isfield(sim_data, 'scenario') && strcmpi(sim_data.scenario, 'disturbance')
            axs_f1 = findall(f1, 'Type', 'axes');
            for k = 1:numel(axs_f1)
                xline(axs_f1(k), sim_data.t_dist, ':', lbl.dist_mark, 'Color', pal.orange, ...
                    'LineWidth', 1.2, 'HandleVisibility', 'off');
            end
        end
        figs(end + 1) = f1; %#ok<AGROW>
        apply_thesis_style(f1, 16.0, 9.5, build_save_path(opts, 'Trajectory'));

        %% 2. Attitude Angles (Roll, Pitch, Yaw grouped smartly)
        f2 = figure('Name', [title_prefix ' - ' lbl.fig_att], 'NumberTitle', 'off', 'Visible', opts.visible);
        ang_scale = get_angle_scale(opts.angle_unit);
        phi_v   = x_true(:, 4) * ang_scale;
        theta_v = x_true(:, 5) * ang_scale;
        psi_v   = x_true(:, 6) * ang_scale;
        psi_ref = x_ref(:, 4)  * ang_scale;
        has_yaw_ref = max(abs(psi_ref)) >= 1e-4;

        if ~has_yaw_ref
            ax = axes(f2); %#ok<LAXES>
            hold(ax, 'on');
            plot(ax, t, phi_v,   '-',  'Color', pal.blue,   'LineWidth', 1.6);
            plot(ax, t, theta_v, '-.', 'Color', pal.green,  'LineWidth', 1.6);
            plot(ax, t, psi_v,   '-',  'Color', pal.purple, 'LineWidth', 1.6);
            yline(ax, 0, '--', 'Color', pal.black, 'LineWidth', 1.3);
            xlabel(ax, lbl.time);
            ylabel(ax, lbl.angle_unit_lbl);
            title(ax, [title_prefix ' — ' lbl.att_all]);
            legend(ax, {'\phi (Roll)', '\theta (Pitch)', '\psi (Yaw)', lbl.ref_zero}, 'Location', 'best');
            xlim(ax, [t(1), t(end)]);
            pad_ylim(ax, [phi_v; theta_v; psi_v; 0]);
            hold(ax, 'off');
            figs(end + 1) = f2; %#ok<AGROW>
            apply_thesis_style(f2, 16.0, 9.5, build_save_path(opts, 'Attitude'));
        else
            tl = tiledlayout(f2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
            ax1 = nexttile(tl); hold(ax1, 'on');
            plot(ax1, t, phi_v,   '-',  'Color', pal.blue,  'LineWidth', 1.6);
            plot(ax1, t, theta_v, '-.', 'Color', pal.green, 'LineWidth', 1.6);
            yline(ax1, 0, '--', 'Color', pal.black, 'LineWidth', 1.2);
            ylabel(ax1, lbl.angle_unit_lbl);
            title(ax1, lbl.rp_title);
            legend(ax1, {'\phi (Roll)', '\theta (Pitch)', lbl.ref_zero}, 'Location', 'best');
            pad_ylim(ax1, [phi_v; theta_v; 0]);
            hold(ax1, 'off');

            ax2 = nexttile(tl); hold(ax2, 'on');
            plot(ax2, t, psi_ref, '--', 'Color', pal.black,  'LineWidth', 1.4);
            plot(ax2, t, psi_v,   '-',  'Color', pal.purple, 'LineWidth', 1.8);
            xlabel(ax2, lbl.time);
            ylabel(ax2, lbl.angle_unit_lbl);
            title(ax2, lbl.yaw_title);
            legend(ax2, {'\psi_{ref}', '\psi (Yaw)'}, 'Location', 'best');
            pad_ylim(ax2, [psi_ref; psi_v]);
            hold(ax2, 'off');

            linkaxes([ax1, ax2], 'x');
            xlim(ax1, [t(1), t(end)]);
            title(tl, [title_prefix ' — ' lbl.att_all]);
            figs(end + 1) = f2; %#ok<AGROW>
            apply_thesis_style(f2, 16.0, 11.0, build_save_path(opts, 'Attitude'));
        end

        %% 3. Control Inputs (3x1 shared time axis, shared Mx/My, anti-squashing bounds)
        f3 = plot_control_signals(t, u_sat, u_raw, p, title_prefix, lbl, pal, opts);
        figs(end + 1) = f3; %#ok<AGROW>
        apply_thesis_style(f3, 16.0, 12.2, build_save_path(opts, 'Controls'));

    else
        %% Fuzzy PD / Fuzzy PD + LPF Compact 2x1 Response (No Kalman!)
        f1 = figure('Name', [title_prefix ' - ' lbl.fig_fuzzy], 'NumberTitle', 'off', 'Visible', opts.visible);
        tl = tiledlayout(f1, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

        ax1 = nexttile(tl);
        hold(ax1, 'on');
        if opts.show_meas && isfield(sim_data, 'y_meas') && ~isempty(sim_data.y_meas)
            plot(ax1, t, sim_data.y_meas(:, 3), '-', 'Color', pal.lgray, 'LineWidth', 0.8, ...
                'DisplayName', lbl.z_meas);
        end
        plot(ax1, t, x_ref(:, 1),  '--', 'Color', pal.black, 'LineWidth', 1.4, 'DisplayName', lbl.ref_z);
        plot(ax1, t, x_true(:, 3), '-',  'Color', pal.blue,  'LineWidth', 1.8, 'DisplayName', lbl.z_true);
        ylabel(ax1, lbl.alt_z_m);
        title(ax1, lbl.alt_z);
        legend(ax1, 'Location', 'best');
        if ~isempty(opts.z_ylim)
            ylim(ax1, opts.z_ylim);
        else
            pad_ylim(ax1, [x_ref(:, 1); x_true(:, 3)]);
        end
        hold(ax1, 'off');

        ax2 = nexttile(tl);
        hold(ax2, 'on');
        ang_scale = get_angle_scale(opts.angle_unit);
        phi_v   = x_true(:, 4) * ang_scale;
        theta_v = x_true(:, 5) * ang_scale;
        psi_v   = x_true(:, 6) * ang_scale;
        has_att_ref = max(abs(x_ref(:, 2:4)), [], 'all') >= 1e-4;

        plot(ax2, t, phi_v,   '-',  'Color', pal.blue,   'LineWidth', 1.5, 'DisplayName', '\phi (Roll)');
        plot(ax2, t, theta_v, '-.', 'Color', pal.green,  'LineWidth', 1.5, 'DisplayName', '\theta (Pitch)');
        plot(ax2, t, psi_v,   '-',  'Color', pal.purple, 'LineWidth', 1.5, 'DisplayName', '\psi (Yaw)');
        if ~has_att_ref
            yline(ax2, 0, '--', 'Color', pal.black, 'LineWidth', 1.2, 'DisplayName', lbl.ref_zero);
        else
            plot(ax2, t, x_ref(:, 4) * ang_scale, '--', 'Color', pal.black, 'LineWidth', 1.2, 'DisplayName', '\psi_{ref}');
        end
        xlabel(ax2, lbl.time);
        ylabel(ax2, lbl.angle_unit_lbl);
        title(ax2, lbl.att_all);
        legend(ax2, 'Location', 'best');
        if ~isempty(opts.att_ylim)
            ylim(ax2, opts.att_ylim);
        else
            pad_ylim(ax2, [phi_v; theta_v; psi_v; 0]);
        end
        hold(ax2, 'off');

        linkaxes([ax1, ax2], 'x');
        xlim(ax1, [t(1), t(end)]);
        title(tl, [title_prefix ' — ' lbl.fuzzy_main]);

        figs(end + 1) = f1; %#ok<AGROW>
        apply_thesis_style(f1, 16.0, 11.0, build_save_path(opts, 'Fuzzy_Response'));
    end

    %% Optional Diagnostic Figures (Velocities, Kalman Error if present, 6-DOF Actuators)
    if strcmpi(opts.mode, 'diagnostic')
        f_vel = plot_diagnostic_rates_vel(t, x_true, title_prefix, lbl, pal, opts);
        figs(end + 1) = f_vel; %#ok<AGROW>
        apply_thesis_style(f_vel, 16.0, 10.5, '');

        if has_kalman
            f_kf = plot_diagnostic_kalman(t, x_true, sim_data.x_hat, title_prefix, lbl, opts);
            figs(end + 1) = f_kf; %#ok<AGROW>
            apply_thesis_style(f_kf, 16.0, 11.0, '');
        end

        if isfield(sim_data, 'w_rotors') && isfield(sim_data, 'alpha_actual') ...
                && ~isempty(sim_data.w_rotors) && ~isempty(sim_data.alpha_actual)
            f_act = plot_6dof_actuators(t, sim_data, u_sat, p, title_prefix, lbl, pal, opts);
            figs(end + 1) = f_act; %#ok<AGROW>
            apply_thesis_style(f_act, 16.0, 11.0, '');
        end
    end
end

%% ========================================================================
% Helper Functions
%% ========================================================================

function opts = parse_opts(in)
    opts.mode        = 'thesis';
    opts.lang        = 'en';
    opts.angle_unit  = 'deg';
    opts.visible     = 'on';
    opts.show_meas   = false;
    opts.mark_dist   = true;
    opts.z_ylim      = [];
    opts.att_ylim    = [];
    opts.save_dir    = '';
    opts.save_prefix = '';

    fn = fieldnames(in);
    for i = 1:numel(fn)
        opts.(fn{i}) = in.(fn{i});
    end
end

function s = get_angle_scale(unit_str)
    if strcmpi(unit_str, 'deg')
        s = 180 / pi;
    else
        s = 1.0;
    end
end

function path_str = build_save_path(opts, suffix)
    path_str = '';
    if ~isempty(opts.save_dir)
        prefix = opts.save_prefix;
        if isempty(prefix)
            prefix = 'Tricopter';
        end
        path_str = fullfile(opts.save_dir, sprintf('%s_%s.png', prefix, suffix));
    end
end

function pad_ylim(ax, vals)
    v = vals(:);
    v = v(isfinite(v));
    if isempty(v)
        return;
    end
    vmin = min(v);
    vmax = max(v);
    span = vmax - vmin;
    if span < 1e-4
        pad = max(0.05, abs(vmax) * 0.25);
    else
        pad = 0.12 * span;
    end
    ylim(ax, [vmin - pad, vmax + pad]);
end

function show_lim = should_show_bounds(u_s, u_r, u_lo, u_hi)
    has_sat   = max(abs(u_r(:) - u_s(:))) > 1e-4;
    near_pos  = max(u_s(:)) >= 0.70 * u_hi;
    near_neg  = min(u_s(:)) <= 0.70 * u_lo;
    show_lim  = has_sat || near_pos || near_neg;
end

function f = plot_control_signals(t, u_sat, u_raw, p, title_prefix, lbl, pal, opts)
    f  = figure('Name', [title_prefix ' - ' lbl.fig_ctrl], 'NumberTitle', 'off', 'Visible', opts.visible);
    tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Tile 1: Delta Thrust
    ax1 = nexttile(tl); hold(ax1, 'on');
    plot(ax1, t, u_sat(:, 1), '-', 'Color', pal.blue, 'LineWidth', 1.7, 'DisplayName', '\Delta T (N)');
    vals1 = u_sat(:, 1);
    if should_show_bounds(u_sat(:, 1), u_raw(:, 1), p.u_min(1), p.u_max(1))
        plot(ax1, t, u_raw(:, 1), '--', 'Color', pal.red, 'LineWidth', 1.1, 'DisplayName', '\Delta T_{raw}');
        yline(ax1, p.u_max(1), ':', 'Color', pal.gray, 'LineWidth', 1.0, 'DisplayName', lbl.limits);
        yline(ax1, p.u_min(1), ':', 'Color', pal.gray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        vals1 = [vals1; p.u_max(1); p.u_min(1)];
    end
    ylabel(ax1, '\Delta T (N)');
    title(ax1, lbl.ctrl_thrust);
    legend(ax1, 'Location', 'best');
    pad_ylim(ax1, vals1);
    hold(ax1, 'off');

    % Tile 2: Grouped Roll & Pitch Moments (Mx, My)
    ax2 = nexttile(tl); hold(ax2, 'on');
    plot(ax2, t, u_sat(:, 2), '-',  'Color', pal.blue,  'LineWidth', 1.6, 'DisplayName', 'M_x (Roll)');
    plot(ax2, t, u_sat(:, 3), '-.', 'Color', pal.green, 'LineWidth', 1.6, 'DisplayName', 'M_y (Pitch)');
    vals2 = [u_sat(:, 2); u_sat(:, 3)];
    if should_show_bounds(u_sat(:, 2), u_raw(:, 2), p.u_min(2), p.u_max(2)) || ...
       should_show_bounds(u_sat(:, 3), u_raw(:, 3), p.u_min(3), p.u_max(3))
        plot(ax2, t, u_raw(:, 2), '--', 'Color', pal.red, 'LineWidth', 1.0, 'DisplayName', 'M_{x,raw}');
        yline(ax2, p.u_max(2), ':', 'Color', pal.gray, 'LineWidth', 1.0, 'DisplayName', lbl.limits);
        yline(ax2, p.u_min(2), ':', 'Color', pal.gray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        vals2 = [vals2; p.u_max(2); p.u_min(2)];
    end
    ylabel(ax2, 'M_x, M_y (N\cdotm)');
    title(ax2, lbl.ctrl_moment);
    legend(ax2, 'Location', 'best');
    pad_ylim(ax2, vals2);
    hold(ax2, 'off');

    % Tile 3: Tail Servo Tilt Angle alpha (Yaw torque command)
    ax3 = nexttile(tl); hold(ax3, 'on');
    asc = get_angle_scale(opts.angle_unit);
    a_sat = u_sat(:, 4) * asc;
    a_raw = u_raw(:, 4) * asc;
    plot(ax3, t, a_sat, '-', 'Color', pal.purple, 'LineWidth', 1.7, 'DisplayName', lbl.alpha_cmd);
    vals3 = a_sat;
    if should_show_bounds(u_sat(:, 4), u_raw(:, 4), p.u_min(4), p.u_max(4))
        plot(ax3, t, a_raw, '--', 'Color', pal.red, 'LineWidth', 1.1, 'DisplayName', lbl.alpha_raw);
        yline(ax3, p.u_max(4) * asc, ':', 'Color', pal.gray, 'LineWidth', 1.0, 'DisplayName', lbl.limits);
        yline(ax3, p.u_min(4) * asc, ':', 'Color', pal.gray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        vals3 = [vals3; p.u_max(4) * asc; p.u_min(4) * asc];
    end
    xlabel(ax3, lbl.time);
    ylabel(ax3, lbl.servo_unit_lbl);
    title(ax3, lbl.ctrl_servo);
    legend(ax3, 'Location', 'best');
    pad_ylim(ax3, vals3);
    hold(ax3, 'off');

    linkaxes([ax1, ax2, ax3], 'x');
    xlim(ax1, [t(1), t(end)]);
    title(tl, [title_prefix ' — ' lbl.fig_ctrl]);
end

function f = plot_diagnostic_rates_vel(t, x_true, title_prefix, lbl, pal, opts)
    f  = figure('Name', [title_prefix ' - Velocities & Rates'], 'NumberTitle', 'off', 'Visible', opts.visible);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile(tl); hold(ax1, 'on');
    plot(ax1, t, x_true(:, 7), '-',  'Color', pal.blue,  'LineWidth', 1.5);
    plot(ax1, t, x_true(:, 8), '-.', 'Color', pal.green, 'LineWidth', 1.5);
    plot(ax1, t, x_true(:, 9), '-',  'Color', pal.red,   'LineWidth', 1.5);
    ylabel(ax1, lbl.vel_mps); title(ax1, lbl.vel_title);
    legend(ax1, {'v_x', 'v_y', 'v_z'}, 'Location', 'best'); hold(ax1, 'off');

    ax2 = nexttile(tl); hold(ax2, 'on');
    plot(ax2, t, x_true(:, 10), '-',  'Color', pal.blue,   'LineWidth', 1.5);
    plot(ax2, t, x_true(:, 11), '-.', 'Color', pal.green,  'LineWidth', 1.5);
    plot(ax2, t, x_true(:, 12), '-',  'Color', pal.purple, 'LineWidth', 1.5);
    xlabel(ax2, lbl.time); ylabel(ax2, lbl.rate_rps); title(ax2, lbl.rate_title);
    legend(ax2, {'p', 'q', 'r'}, 'Location', 'best'); hold(ax2, 'off');

    linkaxes([ax1, ax2], 'x'); xlim(ax1, [t(1), t(end)]);
    title(tl, [title_prefix ' — ' lbl.vel_rate_sup]);
end

function f = plot_diagnostic_kalman(t, x_true, x_hat, title_prefix, lbl, opts)
    f = figure('Name', [title_prefix ' - Kalman Error'], 'NumberTitle', 'off', 'Visible', opts.visible);
    err_est = x_true - x_hat;
    asc = get_angle_scale(opts.angle_unit);

    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax1 = nexttile(tl); plot(ax1, t, err_est(:, 1:3), 'LineWidth', 1.3);
    ylabel(ax1, lbl.pos_m); title(ax1, 'e_x, e_y, e_z'); legend(ax1, {'e_x', 'e_y', 'e_z'}, 'Location', 'best');

    ax2 = nexttile(tl); plot(ax2, t, err_est(:, 4:6) * asc, 'LineWidth', 1.3);
    ylabel(ax2, lbl.angle_unit_lbl); title(ax2, 'e_\phi, e_\theta, e_\psi'); legend(ax2, {'e_\phi', 'e_\theta', 'e_\psi'}, 'Location', 'best');

    ax3 = nexttile(tl); plot(ax3, t, err_est(:, 7:9), 'LineWidth', 1.3);
    xlabel(ax3, lbl.time); ylabel(ax3, lbl.vel_mps); title(ax3, 'e_{vx}, e_{vy}, e_{vz}'); legend(ax3, {'e_{vx}', 'e_{vy}', 'e_{vz}'}, 'Location', 'best');

    ax4 = nexttile(tl); plot(ax4, t, err_est(:, 10:12), 'LineWidth', 1.3);
    xlabel(ax4, lbl.time); ylabel(ax4, lbl.rate_rps); title(ax4, 'e_p, e_q, e_r'); legend(ax4, {'e_p', 'e_q', 'e_r'}, 'Location', 'best');

    linkaxes([ax1, ax2, ax3, ax4], 'x'); xlim(ax1, [t(1), t(end)]);
    title(tl, [title_prefix ' — ' lbl.kf_err_title]);
end

function f = plot_6dof_actuators(t, sim_data, u_sat, p, title_prefix, lbl, pal, opts)
    f  = figure('Name', [title_prefix ' - 6-DOF Actuators'], 'NumberTitle', 'off', 'Visible', opts.visible);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile(tl); hold(ax1, 'on');
    rpm = sim_data.w_rotors * 60 / (2 * pi);
    plot(ax1, t, rpm(:, 1), '-',  'Color', pal.blue,  'LineWidth', 1.5, 'DisplayName', lbl.m1_name);
    plot(ax1, t, rpm(:, 2), '-.', 'Color', pal.green, 'LineWidth', 1.5, 'DisplayName', lbl.m2_name);
    plot(ax1, t, rpm(:, 3), '-',  'Color', pal.red,   'LineWidth', 1.6, 'DisplayName', lbl.m3_name);
    yline(ax1, p.w_hover * 60 / (2 * pi), '--', 'Color', pal.black, 'LineWidth', 1.0, 'DisplayName', 'Hover RPM');
    ylabel(ax1, lbl.rpm_lbl);
    title(ax1, lbl.rotor_title);
    legend(ax1, 'Location', 'best');
    pad_ylim(ax1, [rpm(:); p.w_hover * 60 / (2 * pi)]);
    hold(ax1, 'off');

    ax2 = nexttile(tl); hold(ax2, 'on');
    a_act = rad2deg(sim_data.alpha_actual);
    a_cmd = rad2deg(p.alpha_trim + u_sat(:, 4));
    plot(ax2, t, a_cmd, '--', 'Color', pal.red,  'LineWidth', 1.3, 'DisplayName', '\alpha_{cmd}');
    plot(ax2, t, a_act, '-',  'Color', pal.blue, 'LineWidth', 1.7, 'DisplayName', '\alpha_{actual}');
    yline(ax2, rad2deg(p.alpha_trim), ':', 'Color', pal.gray, 'LineWidth', 1.0, 'DisplayName', '\alpha_{trim} = 2.37 deg');
    xlabel(ax2, lbl.time); ylabel(ax2, lbl.servo_act_lbl);
    title(ax2, lbl.servo_act_title);
    legend(ax2, 'Location', 'best');
    pad_ylim(ax2, [a_act; a_cmd; rad2deg(p.alpha_trim)]);
    hold(ax2, 'off');

    linkaxes([ax1, ax2], 'x'); xlim(ax1, [t(1), t(end)]);
    title(tl, [title_prefix ' — ' lbl.act_6dof]);
end

function lbl = get_labels(lang, angle_unit)
    is_deg = strcmpi(angle_unit, 'deg');
    if strcmpi(lang, 'en')
        lbl.time           = 'Time (s)';
        lbl.pos_m          = 'Position (m)';
        lbl.alt_z_m        = 'Altitude Z (m)';
        lbl.alt_z          = 'Altitude Response Z(t)';
        lbl.fig_traj       = 'Trajectory Tracking';
        lbl.traj_xyz       = 'XYZ Trajectory Tracking';
        lbl.ref_common     = 'Reference (x, y, z)';
        lbl.ref_zero       = 'Reference = 0';
        lbl.ref_z          = 'Reference Z_{ref}';
        lbl.z_true         = 'True Altitude Z';
        lbl.z_meas         = 'Noisy Measurement Z_{meas}';
        lbl.fig_att        = 'Attitude Response';
        lbl.att_all        = 'Attitude Angles (\phi, \theta, \psi)';
        lbl.rp_title       = 'Roll (\phi) & Pitch (\theta)';
        lbl.yaw_title      = 'Yaw Angle (\psi)';
        lbl.fig_ctrl       = 'Control Inputs';
        lbl.ctrl_thrust    = 'Delta Thrust \Delta T around Hover';
        lbl.ctrl_moment    = 'Roll (M_x) & Pitch (M_y) Torques';
        lbl.ctrl_servo     = 'Tail Servo Tilt \Delta\alpha (generates Yaw torque M_z)';
        lbl.alpha_cmd      = '\Delta\alpha_{sat}';
        lbl.alpha_raw      = '\Delta\alpha_{raw}';
        lbl.limits         = 'Limits';
        lbl.fig_fuzzy      = 'Altitude & Attitude Response';
        lbl.fuzzy_main     = 'Altitude Z & Attitude Response';
        lbl.dist_mark      = 'Disturbance';
        lbl.vel_mps        = 'Velocity (m/s)';
        lbl.vel_title      = 'Translational Velocities (v_x, v_y, v_z)';
        lbl.rate_rps       = 'Angular Rate (rad/s)';
        lbl.rate_title     = 'Body Angular Rates (p, q, r)';
        lbl.vel_rate_sup   = 'Velocities & Angular Rates';
        lbl.kf_err_title   = 'Kalman Predictor Estimation Error (x_{true} - x_{hat})';
        lbl.rotor_title    = 'BLDC Rotor Speeds (M_1, M_2, M_3)';
        lbl.servo_act_title= 'Tail Servo Tilt (\alpha_{actual} vs \alpha_{cmd})';
        lbl.act_6dof       = '6-DOF Physical Actuators';
        lbl.m1_name        = '\omega_1 (Front-Right)';
        lbl.m2_name        = '\omega_2 (Front-Left)';
        lbl.m3_name        = '\omega_3 (Tail)';
        lbl.rpm_lbl        = 'Speed (RPM)';
        lbl.servo_act_lbl  = '\alpha (deg)';
        if is_deg
            lbl.angle_unit_lbl = 'Angle (deg)';
            lbl.servo_unit_lbl = '\Delta\alpha (deg)';
        else
            lbl.angle_unit_lbl = 'Angle (rad)';
            lbl.servo_unit_lbl = '\Delta\alpha (rad)';
        end
    else
        lbl.time           = 'Thời gian (s)';
        lbl.pos_m          = 'Vị trí (m)';
        lbl.alt_z_m        = 'Độ cao Z (m)';
        lbl.alt_z          = 'Đáp ứng độ cao Z(t)';
        lbl.fig_traj       = 'Bám quỹ đạo XYZ';
        lbl.traj_xyz       = 'Đáp ứng bám quỹ đạo theo trục X, Y, Z';
        lbl.ref_common     = 'Tham chiếu chung';
        lbl.ref_zero       = 'Tham chiếu = 0';
        lbl.ref_z          = 'Tham chiếu Z_{ref}';
        lbl.z_true         = 'Độ cao thực Z';
        lbl.z_meas         = 'Tín hiệu đo nhiễu Z_{meas}';
        lbl.fig_att        = 'Đáp ứng góc tư thế';
        lbl.att_all        = 'Đáp ứng các góc tư thế (\phi, \theta, \psi)';
        lbl.rp_title       = 'Góc Roll (\phi) & Pitch (\theta)';
        lbl.yaw_title      = 'Góc hướng Yaw (\psi)';
        lbl.fig_ctrl       = 'Tín hiệu điều khiển';
        lbl.ctrl_thrust    = 'Lực đẩy bù \Delta T quanh điểm treo';
        lbl.ctrl_moment    = 'Mô-men điều khiển Roll (M_x) & Pitch (M_y)';
        lbl.ctrl_servo     = 'Góc nghiêng Servo đuôi \Delta\alpha (tạo mô-men Yaw M_z)';
        lbl.alpha_cmd      = '\Delta\alpha_{sat}';
        lbl.alpha_raw      = '\Delta\alpha_{raw}';
        lbl.limits         = 'Ngưỡng bão hòa';
        lbl.fig_fuzzy      = 'Độ cao & Góc tư thế';
        lbl.fuzzy_main     = 'Đáp ứng độ cao Z và các góc tư thế';
        lbl.dist_mark      = 'Nhiễu tải +20%';
        lbl.vel_mps        = 'Vận tốc (m/s)';
        lbl.vel_title      = 'Vận tốc tịnh tiến (v_x, v_y, v_z)';
        lbl.rate_rps       = 'Vận tốc góc (rad/s)';
        lbl.rate_title     = 'Vận tốc góc hệ thân (p, q, r)';
        lbl.vel_rate_sup   = 'Vận tốc dài & Vận tốc góc';
        lbl.kf_err_title   = 'Sai số ước lượng Kalman (x_{true} - x_{hat})';
        lbl.rotor_title    = 'Tốc độ 3 động cơ BLDC (M_1, M_2, M_3)';
        lbl.servo_act_title= 'Góc nghiêng Servo đuôi (\alpha_{actual} vs \alpha_{cmd})';
        lbl.act_6dof       = 'Cơ cấu chấp hành Mixer 6-DOF';
        lbl.m1_name        = '\omega_1 (Trước phải)';
        lbl.m2_name        = '\omega_2 (Trước trái)';
        lbl.m3_name        = '\omega_3 (Đuôi)';
        lbl.rpm_lbl        = 'Tốc độ (RPM)';
        lbl.servo_act_lbl  = '\alpha (độ)';
        if is_deg
            lbl.angle_unit_lbl = 'Góc (độ)';
            lbl.servo_unit_lbl = '\Delta\alpha (độ)';
        else
            lbl.angle_unit_lbl = 'Góc (rad)';
            lbl.servo_unit_lbl = '\Delta\alpha (rad)';
        end
    end
end
