function figs = plot_compare_results(sd_all, p, opts)
% PLOT_COMPARE_RESULTS Unified multi-controller 2D comparison figures by plot type.
%
% Consolidates all controllers in a compare run (3 controllers for 'compare_task',
% 4 controllers for 'compare_pbl6') into 3 synchronized comparison windows:
%   1) Compare — Trajectory & Position (X, Y, Z, Yaw or Top-Down X-Y Orbit)
%   2) Compare — Attitude Angles (Roll, Pitch, Yaw)
%   3) Compare — Control Inputs (dT, Mx, My, Tail Servo alpha)
%
% Usage:
%   figs = plot_compare_results(sd_all, p, opts);

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end
    if nargin < 3 || isempty(opts)
        opts = struct();
    end

    opts = parse_compare_opts(opts);
    pal  = apply_thesis_style();

    if ~iscell(sd_all)
        sd_all = {sd_all};
    end
    sd_all = sd_all(:).';
    n_ctrl = numel(sd_all);

    ang_scale = 180 / pi;
    ang_unit  = 'deg';
    if strcmpi(opts.angle_unit, 'rad')
        ang_scale = 1.0;
        ang_unit  = 'rad';
    end

    is_circle = isfield(sd_all{1}, 'task_type') && strcmpi(sd_all{1}.task_type, 'circle');
    t_max     = max(cellfun(@(s) s.t(end), sd_all));

    if is_circle
        task_tag = 'Task 2 Circle';
    else
        task_tag = 'Task 1 Setpoint';
    end
    ctrl_tag  = sprintf('%d Controllers', n_ctrl);
    noise_str = '';
    if ~isempty(opts.noise_tag)
        noise_str = [', ' opts.noise_tag];
    end
    hdr_suffix = sprintf('%s (%s%s)', task_tag, ctrl_tag, noise_str);

    % Resolve consistent per-controller line styles
    styles = cell(1, n_ctrl);
    names  = cell(1, n_ctrl);
    for i = 1:n_ctrl
        cname = sprintf('Controller %d', i);
        if isfield(sd_all{i}, 'controller') && ~isempty(sd_all{i}.controller)
            cname = sd_all{i}.controller;
        end
        names{i}  = cname;
        styles{i} = get_controller_style(cname, pal);
    end

    figs = gobjects(1, 3);

    %% ====================================================================
    % Window 1: Trajectory & Position (2x2)
    %% ====================================================================
    f1  = figure('Name', ['Compare — Trajectory & Position (' hdr_suffix ')'], ...
                 'NumberTitle', 'off', 'Visible', opts.visible);
    tl1 = tiledlayout(f1, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    if ~is_circle
        ref0 = sd_all{1}.x_ref;
        t_r  = sd_all{1}.t;

        % Tile 1: X (m)
        ax1 = nexttile(tl1); hold(ax1, 'on');
        plot(ax1, t_r, ref0(:, 1), '--', 'Color', pal.black, 'LineWidth', 1.3, 'DisplayName', 'Reference');
        plot_tol_band(ax1, ref0(:, 1), pal);
        vals1 = ref0(:, 1);
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax1, s.t, s.x_true(:, 1), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'DisplayName', names{i});
            vals1 = [vals1; s.x_true(:, 1)]; %#ok<AGROW>
        end
        ylabel(ax1, 'X (m)'); title(ax1, 'Position X');
        pad_ylim(ax1, vals1); hold(ax1, 'off');

        % Tile 2: Y (m)
        ax2 = nexttile(tl1); hold(ax2, 'on');
        plot(ax2, t_r, ref0(:, 2), '--', 'Color', pal.black, 'LineWidth', 1.3, 'HandleVisibility', 'off');
        plot_tol_band(ax2, ref0(:, 2), pal);
        vals2 = ref0(:, 2);
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax2, s.t, s.x_true(:, 2), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            vals2 = [vals2; s.x_true(:, 2)]; %#ok<AGROW>
        end
        ylabel(ax2, 'Y (m)'); title(ax2, 'Position Y');
        pad_ylim(ax2, vals2); hold(ax2, 'off');

        % Tile 3: Z (m)
        ax3 = nexttile(tl1); hold(ax3, 'on');
        plot(ax3, t_r, ref0(:, 3), '--', 'Color', pal.black, 'LineWidth', 1.3, 'HandleVisibility', 'off');
        plot_tol_band(ax3, ref0(:, 3), pal);
        vals3 = ref0(:, 3);
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax3, s.t, s.x_true(:, 3), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            vals3 = [vals3; s.x_true(:, 3)]; %#ok<AGROW>
        end
        xlabel(ax3, 'Time (s)'); ylabel(ax3, 'Z (m)'); title(ax3, 'Altitude Z');
        pad_ylim(ax3, vals3); hold(ax3, 'off');

        % Tile 4: Yaw psi (deg/rad)
        ax4 = nexttile(tl1); hold(ax4, 'on');
        psi_ref = ref0(:, 4) * ang_scale;
        plot(ax4, t_r, psi_ref, '--', 'Color', pal.black, 'LineWidth', 1.3, 'HandleVisibility', 'off');
        plot_tol_band(ax4, psi_ref, pal);
        vals4 = psi_ref;
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            psi_i = s.x_true(:, 6) * ang_scale;
            plot(ax4, s.t, psi_i, st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            vals4 = [vals4; psi_i]; %#ok<AGROW>
        end
        xlabel(ax4, 'Time (s)'); ylabel(ax4, sprintf('\\psi (%s)', ang_unit)); title(ax4, 'Yaw \psi');
        pad_ylim(ax4, vals4); hold(ax4, 'off');

        linkaxes([ax1, ax2, ax3, ax4], 'x');
        xlim(ax1, [0, t_max]);
        lgd1 = legend(ax1, 'Orientation', 'horizontal');
    else
        % Task 2: Circle Mission — X, Y, Z vs Time + Top-Down X-Y Orbit
        ax1 = nexttile(tl1); hold(ax1, 'on');
        yline(ax1, 0, ':', 'Color', pal.lgray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        vals1 = 0;
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax1, s.t, s.x_true(:, 1), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            vals1 = [vals1; s.x_true(:, 1)]; %#ok<AGROW>
        end
        ylabel(ax1, 'X (m)'); title(ax1, 'Position X');
        pad_ylim(ax1, vals1); hold(ax1, 'off');

        ax2 = nexttile(tl1); hold(ax2, 'on');
        yline(ax2, 0, ':', 'Color', pal.lgray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        vals2 = 0;
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax2, s.t, s.x_true(:, 2), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            vals2 = [vals2; s.x_true(:, 2)]; %#ok<AGROW>
        end
        ylabel(ax2, 'Y (m)'); title(ax2, 'Position Y');
        pad_ylim(ax2, vals2); hold(ax2, 'off');

        ax3 = nexttile(tl1); hold(ax3, 'on');
        z_alt = 2.0;
        if isfield(sd_all{1}, 'traj_info') && isfield(sd_all{1}.traj_info, 'z_alt')
            z_alt = sd_all{1}.traj_info.z_alt;
        end
        yline(ax3, z_alt, '--', 'Color', pal.black, 'LineWidth', 1.2, 'HandleVisibility', 'off');
        yline(ax3, 0,     ':',  'Color', pal.lgray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        vals3 = [0; z_alt];
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax3, s.t, s.x_true(:, 3), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            vals3 = [vals3; s.x_true(:, 3)]; %#ok<AGROW>
        end
        xlabel(ax3, 'Time (s)'); ylabel(ax3, 'Z (m)'); title(ax3, 'Altitude Z');
        pad_ylim(ax3, vals3); hold(ax3, 'off');

        ax4 = nexttile(tl1); hold(ax4, 'on');
        R = 1.5;
        if isfield(sd_all{1}, 'traj_info') && isfield(sd_all{1}.traj_info, 'radius')
            R = sd_all{1}.traj_info.radius;
        end
        th = linspace(0, 2*pi, 240).';
        plot(ax4, R*cos(th), R*sin(th), '--', 'Color', pal.black, 'LineWidth', 1.3, 'DisplayName', 'Reference');
        plot(ax4, 0, 0, 'kx', 'MarkerSize', 7, 'LineWidth', 1.2, 'HandleVisibility', 'off');
        vals4x = R*cos(th); vals4y = R*sin(th);
        for i = 1:n_ctrl
            s = sd_all{i}; st = styles{i};
            plot(ax4, s.x_true(:, 1), s.x_true(:, 2), st.ls, 'Color', st.color, 'LineWidth', st.lw, 'DisplayName', names{i});
            vals4x = [vals4x; s.x_true(:, 1)]; %#ok<AGROW>
            vals4y = [vals4y; s.x_true(:, 2)]; %#ok<AGROW>
        end
        axis(ax4, 'equal');
        pad_xy_equal(ax4, vals4x, vals4y);
        xlabel(ax4, 'X (m)'); ylabel(ax4, 'Y (m)'); title(ax4, 'Top-Down X-Y Orbit');
        hold(ax4, 'off');

        linkaxes([ax1, ax2, ax3], 'x');
        xlim(ax1, [0, t_max]);
        lgd1 = legend(ax4, 'Orientation', 'horizontal');
    end

    lgd1.Layout.Tile = 'north';
    title(tl1, ['Trajectory & Position — ' hdr_suffix]);
    figs(1) = f1;
    apply_thesis_style(f1, 22.0, 13.5, build_save_path(opts, 'Compare_Trajectory'));

    %% ====================================================================
    % Window 2: Attitude Angles (3x1: Roll, Pitch, Yaw)
    %% ====================================================================
    f2  = figure('Name', ['Compare — Attitude Angles (' hdr_suffix ')'], ...
                 'NumberTitle', 'off', 'Visible', opts.visible);
    tl2 = tiledlayout(f2, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Tile 1: Roll phi
    ax_phi = nexttile(tl2); hold(ax_phi, 'on');
    yline(ax_phi, 0, '--', 'Color', pal.black, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    vals_phi = 0;
    for i = 1:n_ctrl
        s = sd_all{i}; st = styles{i};
        phi_i = s.x_true(:, 4) * ang_scale;
        plot(ax_phi, s.t, phi_i, st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
        vals_phi = [vals_phi; phi_i]; %#ok<AGROW>
    end
    ylabel(ax_phi, sprintf('\\phi (%s)', ang_unit)); title(ax_phi, 'Roll Angle \phi');
    pad_ylim(ax_phi, vals_phi); hold(ax_phi, 'off');

    % Tile 2: Pitch theta
    ax_th = nexttile(tl2); hold(ax_th, 'on');
    yline(ax_th, 0, '--', 'Color', pal.black, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    vals_th = 0;
    for i = 1:n_ctrl
        s = sd_all{i}; st = styles{i};
        th_i = s.x_true(:, 5) * ang_scale;
        plot(ax_th, s.t, th_i, st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
        vals_th = [vals_th; th_i]; %#ok<AGROW>
    end
    ylabel(ax_th, sprintf('\\theta (%s)', ang_unit)); title(ax_th, 'Pitch Angle \theta');
    pad_ylim(ax_th, vals_th); hold(ax_th, 'off');

    % Tile 3: Yaw psi
    ax_psi = nexttile(tl2); hold(ax_psi, 'on');
    if ~is_circle
        psi_ref = sd_all{1}.x_ref(:, 4) * ang_scale;
        plot(ax_psi, sd_all{1}.t, psi_ref, '--', 'Color', pal.black, 'LineWidth', 1.3, 'DisplayName', 'Reference');
        vals_psi = psi_ref;
    else
        yline(ax_psi, 0, '--', 'Color', pal.black, 'LineWidth', 1.2, 'DisplayName', 'Reference');
        vals_psi = 0;
    end
    for i = 1:n_ctrl
        s = sd_all{i}; st = styles{i};
        psi_i = s.x_true(:, 6) * ang_scale;
        plot(ax_psi, s.t, psi_i, st.ls, 'Color', st.color, 'LineWidth', st.lw, 'DisplayName', names{i});
        vals_psi = [vals_psi; psi_i]; %#ok<AGROW>
    end
    xlabel(ax_psi, 'Time (s)');
    ylabel(ax_psi, sprintf('\\psi (%s)', ang_unit)); title(ax_psi, 'Yaw Angle \psi');
    pad_ylim(ax_psi, vals_psi); hold(ax_psi, 'off');

    linkaxes([ax_phi, ax_th, ax_psi], 'x');
    xlim(ax_phi, [0, t_max]);
    lgd2 = legend(ax_psi, 'Orientation', 'horizontal');
    lgd2.Layout.Tile = 'north';
    title(tl2, ['Attitude Angles — ' hdr_suffix]);
    figs(2) = f2;
    apply_thesis_style(f2, 20.0, 14.5, build_save_path(opts, 'Compare_Attitude'));

    %% ====================================================================
    % Window 3: Control Inputs (2x2: dT, Mx, My, Tail Servo alpha)
    %% ====================================================================
    f3  = figure('Name', ['Compare — Control Inputs (' hdr_suffix ')'], ...
                 'NumberTitle', 'off', 'Visible', opts.visible);
    tl3 = tiledlayout(f3, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ctrl_specs = {
        1, 1.0,       sprintf('\\DeltaT (N)'),         'Thrust Perturbation \DeltaT', [p.u_min(1), p.u_max(1)], true
        2, 1.0,       'M_x (N\cdotm)',                  'Roll Torque M_x',             [p.u_min(2), p.u_max(2)], false
        3, 1.0,       'M_y (N\cdotm)',                  'Pitch Torque M_y',            [p.u_min(3), p.u_max(3)], false
        4, ang_scale, sprintf('\\alpha (%s)', ang_unit), 'Tail Servo Tilt \alpha',     [p.u_min(4), p.u_max(4)] * ang_scale, true
    };

    ax_u = gobjects(1, 4);
    for k = 1:4
        col_idx = ctrl_specs{k, 1};
        scale_k = ctrl_specs{k, 2};
        ylbl_k  = ctrl_specs{k, 3};
        title_k = ctrl_specs{k, 4};
        lims_k  = ctrl_specs{k, 5};
        use_ref = (k == 1);

        axk = nexttile(tl3); hold(axk, 'on');
        ax_u(k) = axk;
        yline(axk, 0, ':', 'Color', pal.lgray, 'LineWidth', 0.9, 'HandleVisibility', 'off');

        vals_k = 0;
        for i = 1:n_ctrl
            s  = sd_all{i};
            st = styles{i};
            uk = s.u_sat(:, col_idx) * scale_k;
            if use_ref
                plot(axk, s.t, uk, st.ls, 'Color', st.color, 'LineWidth', st.lw, 'DisplayName', names{i});
            else
                plot(axk, s.t, uk, st.ls, 'Color', st.color, 'LineWidth', st.lw, 'HandleVisibility', 'off');
            end
            vals_k = [vals_k; uk]; %#ok<AGROW>
        end

        % Anti-squashing saturation lines: only draw if any controller approaches >= 70% of bound
        if max(vals_k) >= 0.70 * lims_k(2)
            yline(axk, lims_k(2), '--', 'Color', pal.red, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            vals_k = [vals_k; lims_k(2)]; %#ok<AGROW>
        end
        if min(vals_k) <= 0.70 * lims_k(1)
            yline(axk, lims_k(1), '--', 'Color', pal.red, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            vals_k = [vals_k; lims_k(1)]; %#ok<AGROW>
        end

        if k >= 3
            xlabel(axk, 'Time (s)');
        end
        ylabel(axk, ylbl_k);
        title(axk, title_k);
        pad_ylim(axk, vals_k);
        hold(axk, 'off');
    end

    linkaxes(ax_u, 'x');
    xlim(ax_u(1), [0, t_max]);
    lgd3 = legend(ax_u(1), 'Orientation', 'horizontal');
    lgd3.Layout.Tile = 'north';
    title(tl3, ['Control Inputs — ' hdr_suffix]);
    figs(3) = f3;
    apply_thesis_style(f3, 22.0, 13.5, build_save_path(opts, 'Compare_Controls'));

    %% Cascade visible windows cleanly so they do not stack completely on top of each other
    if strcmpi(opts.visible, 'on')
        set(f1, 'Position', [1.0, 4.8, 22.0, 13.5]);
        set(f2, 'Position', [2.8, 3.0, 20.0, 14.5]);
        set(f3, 'Position', [4.6, 1.2, 22.0, 13.5]);
    end
end

%% ========================================================================
% Local Helpers
%% ========================================================================

function opts = parse_compare_opts(in)
    opts.angle_unit  = 'deg';
    opts.visible     = 'on';
    opts.save_dir    = '';
    opts.save_prefix = '';
    opts.noise_tag   = '';
    if ~isstruct(in), return; end
    fn = fieldnames(in);
    for i = 1:numel(fn)
        opts.(fn{i}) = in.(fn{i});
    end
end

function st = get_controller_style(cname, pal)
    key = lower(char(cname));
    if contains(key, 'lqg')
        st = struct('color', pal.blue,   'ls', '-',  'lw', 1.6);
    elseif contains(key, 'lqi')
        st = struct('color', pal.green,  'ls', '-',  'lw', 1.7);
    elseif contains(key, 'fuzzy')
        st = struct('color', pal.orange, 'ls', '-.', 'lw', 1.6);
    elseif contains(key, 'mpc')
        st = struct('color', pal.red,    'ls', '-',  'lw', 1.9);
    else
        st = struct('color', pal.purple, 'ls', ':',  'lw', 1.6);
    end
end

function plot_tol_band(ax, r, pal)
    amp = abs(r(end) - r(1));
    if amp > 1e-4
        tol = 0.02 * amp;
        yline(ax, r(end) + tol, ':', 'Color', pal.gray, 'LineWidth', 0.8, 'HandleVisibility', 'off');
        yline(ax, r(end) - tol, ':', 'Color', pal.gray, 'LineWidth', 0.8, 'HandleVisibility', 'off');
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

function pad_xy_equal(ax, xvals, yvals)
    xv = xvals(:); xv = xv(isfinite(xv));
    yv = yvals(:); yv = yv(isfinite(yv));
    if isempty(xv) || isempty(yv)
        return;
    end
    cx = 0.5 * (min(xv) + max(xv));
    cy = 0.5 * (min(yv) + max(yv));
    half_span = 0.56 * max([max(xv) - min(xv), max(yv) - min(yv), 0.5]);
    xlim(ax, [cx - half_span, cx + half_span]);
    ylim(ax, [cy - half_span, cy + half_span]);
end
