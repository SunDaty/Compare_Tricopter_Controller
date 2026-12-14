function fig = animate_tricopter_3d(sim_data_in, p, opts)
% ANIMATE_TRICOPTER_3D Minimalist 3D Y-Frame Tricopter visualizer with completion Time & Energy.
%
% Features:
%   - Simple uncolored (black wireframe) 3-arm Y-frame and rotor rings
%   - Colored body orientation axes: X_body (blue), Y_body (green), Z_body (red)
%   - Dotted black flight trajectory + clean Time (completion) & Energy display
%   - Asynchronous multi-controller support (1x3 for 3 controllers, 2x2 for 4 controllers):
%     faster controllers hold cleanly at origin with frozen Time & Energy while slower ones finish.

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end
    if nargin < 3 || isempty(opts)
        opts = struct();
    end
    if ~isfield(opts, 'fps'),           opts.fps = 30;           end
    if ~isfield(opts, 'max_frames'),    opts.max_frames = inf;   end
    if ~isfield(opts, 'snapshot'),      opts.snapshot = false;   end
    if ~isfield(opts, 'visible'),       opts.visible = 'on';     end
    if ~isfield(opts, 'save_path'),     opts.save_path = '';     end
    if ~isfield(opts, 'shared_bounds'), opts.shared_bounds = false; end
    if ~isfield(opts, 'fig_title'),     opts.fig_title = '';     end
    if ~isfield(opts, 'start_delay'),   opts.start_delay = 2.0;  end

    if iscell(sim_data_in)
        sd_list = sim_data_in(:).';
    else
        sd_list = {sim_data_in};
    end
    n_ctrl   = numel(sd_list);
    is_multi = (n_ctrl > 1);

    %% Populate energy telemetry, reference paths & bounds
    arm_pad = max(0.45, p.L * 1.5);
    tile_bounds = cell(1, n_ctrl);
    all_x = 0; all_y = 0; all_z = 0;
    for i = 1:n_ctrl
        if ~isfield(sd_list{i}, 'energy') || isempty(sd_list{i}.energy)
            sd_list{i}.energy = compute_energy(sd_list{i}, p);
        end
        [rx, ry, rz] = get_geometric_ref_path(sd_list{i});
        sd_list{i}.geom_ref = [rx, ry, rz];

        xi = [sd_list{i}.x_true(:, 1); rx; 0];
        yi = [sd_list{i}.x_true(:, 2); ry; 0];
        zi = [sd_list{i}.x_true(:, 3); rz; 0];
        all_x = [all_x; xi]; %#ok<AGROW>
        all_y = [all_y; yi]; %#ok<AGROW>
        all_z = [all_z; zi]; %#ok<AGROW>

        tb.xlim = [min(xi) - arm_pad, max(xi) + arm_pad];
        tb.ylim = [min(yi) - arm_pad, max(yi) + arm_pad];
        tb.zlim = [min(-0.15, min(zi) - 0.15), max(zi) + arm_pad];
        tile_bounds{i} = tb;
    end

    if opts.shared_bounds || ~is_multi
        sb.xlim = [min(all_x) - arm_pad, max(all_x) + arm_pad];
        sb.ylim = [min(all_y) - arm_pad, max(all_y) + arm_pad];
        sb.zlim = [min(-0.15, min(all_z) - 0.15), max(all_z) + arm_pad];
        for i = 1:n_ctrl
            tile_bounds{i} = sb;
        end
    end

    %% Initialize Figure with Explicit Light Theme
    if is_multi
        if ~isempty(opts.fig_title)
            fig_title = opts.fig_title;
        else
            fig_title = 'Tricopter 3D Round-Trip Mission Comparison';
        end
        if n_ctrl == 3
            n_rows = 1; n_cols = 3;
            fig_w = 28.0; fig_h = 10.5;
        else
            n_cols = ceil(sqrt(n_ctrl));
            n_rows = ceil(n_ctrl / n_cols);
            fig_w = 24.0; fig_h = 16.5;
        end
    else
        cname = 'Tricopter';
        if isfield(sd_list{1}, 'controller'), cname = sd_list{1}.controller; end
        fig_title = [cname ' — 3D Flight Visualization'];
        fig_w = 20.0; fig_h = 14.0;
    end

    fig = figure('Name', fig_title, 'NumberTitle', 'off', 'Visible', opts.visible);
    if isprop(fig, 'Theme')
        try theme(fig, 'light'); catch, end
    end
    set(fig, 'Color', 'w', 'Units', 'centimeters', 'Position', [1.5, 2.0, fig_w, fig_h]);

    scenes = cell(1, n_ctrl);
    if is_multi
        tl = tiledlayout(fig, n_rows, n_cols, 'TileSpacing', 'compact', 'Padding', 'compact');
        for i = 1:n_ctrl
            ax = nexttile(tl);
            scenes{i} = init_scene(ax, sd_list{i}, p, tile_bounds{i}, true);
        end
        title(tl, fig_title, 'FontName', 'Times New Roman', 'FontSize', 12.5, ...
            'FontWeight', 'bold', 'Color', [0.08 0.08 0.08]);
    else
        ax = axes(fig);
        scenes{1} = init_scene(ax, sd_list{1}, p, tile_bounds{1}, false);
    end

    %% Build Frame Schedule Across Maximum Mission Duration (Asynchronous Completion)
    n_t_max   = max(cellfun(@(s) numel(s.t), sd_list));
    dt_sim    = mean(diff(sd_list{1}.t));
    step_anim = max(1, round((1 / opts.fps) / dt_sim));

    if opts.snapshot
        frame_idx = n_t_max;
    else
        frame_idx = 1:step_anim:n_t_max;
        if frame_idx(end) ~= n_t_max
            frame_idx(end + 1) = n_t_max;
        end
        if isfinite(opts.max_frames) && numel(frame_idx) > opts.max_frames
            frame_idx = frame_idx(1:opts.max_frames);
        end
    end

    %% Animation / Render Loop
    if ~opts.snapshot && numel(frame_idx) > 1
        k0 = frame_idx(1);
        for i = 1:n_ctrl
            update_scene(scenes{i}, sd_list{i}, p, k0);
        end
        figure(fig);
        drawnow;
        if opts.start_delay > 0
            pause(opts.start_delay);
            if ~ishandle(fig), return; end
        end
        loop_idx = frame_idx(2:end);
    else
        loop_idx = frame_idx;
    end

    for k = loop_idx
        if ~ishandle(fig), break; end
        for i = 1:n_ctrl
            update_scene(scenes{i}, sd_list{i}, p, k);
        end
        if ~opts.snapshot && numel(frame_idx) > 1
            drawnow limitrate;
        end
    end
    drawnow;

    if ~isempty(opts.save_path)
        out_dir = fileparts(opts.save_path);
        if ~isempty(out_dir) && ~isfolder(out_dir)
            mkdir(out_dir);
        end
        exportgraphics(fig, opts.save_path, 'Resolution', 300, 'BackgroundColor', 'white');
    end
end

%% ========================================================================
% Helper Functions
%% ========================================================================

function [rx, ry, rz] = get_geometric_ref_path(sd)
    if isfield(sd, 'traj_info') && isfield(sd.traj_info, 'task_type')
        tt = lower(string(sd.traj_info.task_type));
        if tt == "setpoint" && isfield(sd.traj_info, 'target')
            tgt = sd.traj_info.target;
            if isfield(sd, 'x_ref') && ~isempty(sd.x_ref) && max(abs(sd.x_ref(end, 1:3))) > 1e-4
                rx = [0; tgt(1)];
                ry = [0; tgt(2)];
                rz = [0; tgt(3)];
            else
                rx = [0; tgt(1); 0];
                ry = [0; tgt(2); 0];
                rz = [0; tgt(3); 0];
            end
            return;
        elseif tt == "circle" && isfield(sd.traj_info, 'z_alt') && isfield(sd.traj_info, 'radius')
            za = sd.traj_info.z_alt;
            R  = sd.traj_info.radius;
            th = linspace(0, 2 * pi, 73).';
            rx = [0; 0; R; R * cos(th); 0; 0];
            ry = [0; 0; 0; R * sin(th); 0; 0];
            rz = [0; za; za; repmat(za, numel(th), 1); za; 0];
            return;
        end
    end
    if isfield(sd, 'track_idx') && sd.track_idx(1) == 1
        rx = sd.x_ref(:, 1);
        ry = sd.x_ref(:, 2);
        rz = sd.x_ref(:, 3);
    else
        rx = zeros(size(sd.t));
        ry = zeros(size(sd.t));
        rz = sd.x_ref(:, 1);
    end
end

function sc = init_scene(ax, sd, p, bounds, is_multi)
    font_name = 'Times New Roman';
    set(ax, 'Color', 'w', 'XColor', [0.1 0.1 0.1], 'YColor', [0.1 0.1 0.1], 'ZColor', [0.1 0.1 0.1], ...
        'FontName', font_name, 'FontSize', 9.5, 'Box', 'off', ...
        'XGrid', 'on', 'YGrid', 'on', 'ZGrid', 'on', 'GridAlpha', 0.22);
    hold(ax, 'on');
    axis(ax, 'equal');
    view(ax, 42, 24);
    xlim(ax, bounds.xlim);
    ylim(ax, bounds.ylim);
    zlim(ax, bounds.zlim);

    xlabel(ax, 'X (m)', 'Color', [0.08 0.08 0.08], 'FontName', font_name);
    ylabel(ax, 'Y (m)', 'Color', [0.08 0.08 0.08], 'FontName', font_name);
    zlabel(ax, 'Z (m)', 'Color', [0.08 0.08 0.08], 'FontName', font_name);

    cname = 'Tricopter';
    if isfield(sd, 'controller'), cname = sd.controller; end
    if is_multi
        sc_tag = '';
        if isfield(sd, 'scenario') && ~isempty(sd.scenario)
            sc_tag = [' (' strrep(sd.scenario, '_', ' ') ')'];
        end
        title(ax, [cname sc_tag], 'FontName', font_name, 'FontSize', 10.5, ...
            'FontWeight', 'bold', 'Color', [0.08 0.08 0.08]);
    else
        title(ax, [cname ' — 3D Trajectory'], 'FontName', font_name, ...
            'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.08 0.08 0.08]);
    end

    xy_span = max(diff(bounds.xlim), diff(bounds.ylim));
    L_vis   = max(p.L, 0.12 * xy_span);
    r_rotor = 0.26 * L_vis;
    sc.p_m1_b = [ L_vis * cosd(60); -L_vis * sind(60); 0];
    sc.p_m2_b = [ L_vis * cosd(60);  L_vis * sind(60); 0];
    sc.p_m3_b = [-L_vis;             0;                0];
    sc.L_axis = 1.25 * L_vis;

    theta_c        = linspace(0, 2 * pi, 25);
    sc.rotor_pts_b = [r_rotor * cos(theta_c); r_rotor * sin(theta_c); zeros(1, 25)];

    if isfield(sd, 'track_idx') && sd.track_idx(1) == 1
        plot3(ax, sd.geom_ref(:, 1), sd.geom_ref(:, 2), sd.geom_ref(:, 3), ...
            '--', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.0, 'DisplayName', 'Reference');
    end

    sc.h_traj   = plot3(ax, nan, nan, nan, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Trajectory');
    sc.h_arm1   = plot3(ax, nan, nan, nan, '-',  'Color', [0.06 0.06 0.06], 'LineWidth', 2.8, 'HandleVisibility', 'off');
    sc.h_arm2   = plot3(ax, nan, nan, nan, '-',  'Color', [0.06 0.06 0.06], 'LineWidth', 2.8, 'HandleVisibility', 'off');
    sc.h_arm3   = plot3(ax, nan, nan, nan, '-',  'Color', [0.06 0.06 0.06], 'LineWidth', 2.8, 'HandleVisibility', 'off');
    sc.h_rot1   = plot3(ax, nan, nan, nan, '-',  'Color', [0.15 0.15 0.15], 'LineWidth', 1.0, 'HandleVisibility', 'off');
    sc.h_rot2   = plot3(ax, nan, nan, nan, '-',  'Color', [0.15 0.15 0.15], 'LineWidth', 1.0, 'HandleVisibility', 'off');
    sc.h_rot3   = plot3(ax, nan, nan, nan, '-',  'Color', [0.15 0.15 0.15], 'LineWidth', 1.0, 'HandleVisibility', 'off');

    sc.h_ax_x   = plot3(ax, nan, nan, nan, '-', 'Color', [0.00 0.25 0.85], 'LineWidth', 1.4, 'DisplayName', 'X_{body}');
    sc.h_ax_y   = plot3(ax, nan, nan, nan, '-', 'Color', [0.00 0.72 0.20], 'LineWidth', 1.4, 'DisplayName', 'Y_{body}');
    sc.h_ax_z   = plot3(ax, nan, nan, nan, '-', 'Color', [0.85 0.10 0.10], 'LineWidth', 1.4, 'DisplayName', 'Z_{body}');

    hud_fs = 10.5;
    if is_multi, hud_fs = 9.0; end
    sc.h_text = text(ax, 0.98, 0.96, '', 'Units', 'normalized', ...
        'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', ...
        'BackgroundColor', 'none', 'EdgeColor', 'none', ...
        'Color', [0.08 0.08 0.08], 'FontSize', hud_fs, 'FontName', font_name);

    if ~is_multi
        legend(ax, 'Location', 'northwest', 'FontName', font_name, 'FontSize', 9.0, ...
            'TextColor', [0.08 0.08 0.08], 'Color', 'w', 'EdgeColor', [0.80 0.80 0.80]);
    end
    hold(ax, 'off');
end

function update_scene(sc, sd, p, k)
    ki    = min(k, numel(sd.t));
    x_pos = sd.x_true(:, 1);
    y_pos = sd.x_true(:, 2);
    z_pos = sd.x_true(:, 3);

    phi   = sd.x_true(ki, 4);
    theta = sd.x_true(ki, 5);
    psi   = sd.x_true(ki, 6);

    if isfield(sd, 'alpha_actual') && ~isempty(sd.alpha_actual)
        ak = sd.alpha_actual(ki);
    else
        ak = p.alpha_trim + sd.u_sat(ki, 4);
    end

    cr = cos(phi);   sr = sin(phi);
    cp = cos(theta); sp = sin(theta);
    cy = cos(psi);   sy = sin(psi);

    R_body = [cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr;
              sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr;
              -sp,    cp*sr,             cp*cr];

    R_tilt = [1, 0,       0;
              0, cos(ak), -sin(ak);
              0, sin(ak),  cos(ak)];

    p_curr = [x_pos(ki); y_pos(ki); z_pos(ki)];
    p_m1_w = p_curr + R_body * sc.p_m1_b;
    p_m2_w = p_curr + R_body * sc.p_m2_b;
    p_m3_w = p_curr + R_body * sc.p_m3_b;

    rot1_w = p_m1_w + R_body * sc.rotor_pts_b;
    rot2_w = p_m2_w + R_body * sc.rotor_pts_b;
    rot3_w = p_m3_w + R_body * (R_tilt * sc.rotor_pts_b);

    ex_w = p_curr + R_body * [sc.L_axis; 0; 0];
    ey_w = p_curr + R_body * [0; sc.L_axis; 0];
    ez_w = p_curr + R_body * [0; 0; sc.L_axis];

    set(sc.h_traj, 'XData', x_pos(1:ki), 'YData', y_pos(1:ki), 'ZData', z_pos(1:ki));
    set(sc.h_arm1, 'XData', [p_curr(1), p_m1_w(1)], 'YData', [p_curr(2), p_m1_w(2)], 'ZData', [p_curr(3), p_m1_w(3)]);
    set(sc.h_arm2, 'XData', [p_curr(1), p_m2_w(1)], 'YData', [p_curr(2), p_m2_w(2)], 'ZData', [p_curr(3), p_m2_w(3)]);
    set(sc.h_arm3, 'XData', [p_curr(1), p_m3_w(1)], 'YData', [p_curr(2), p_m3_w(2)], 'ZData', [p_curr(3), p_m3_w(3)]);
    set(sc.h_rot1, 'XData', rot1_w(1, :), 'YData', rot1_w(2, :), 'ZData', rot1_w(3, :));
    set(sc.h_rot2, 'XData', rot2_w(1, :), 'YData', rot2_w(2, :), 'ZData', rot2_w(3, :));
    set(sc.h_rot3, 'XData', rot3_w(1, :), 'YData', rot3_w(2, :), 'ZData', rot3_w(3, :));

    set(sc.h_ax_x, 'XData', [p_curr(1), ex_w(1)], 'YData', [p_curr(2), ex_w(2)], 'ZData', [p_curr(3), ex_w(3)]);
    set(sc.h_ax_y, 'XData', [p_curr(1), ey_w(1)], 'YData', [p_curr(2), ey_w(2)], 'ZData', [p_curr(3), ey_w(3)]);
    set(sc.h_ax_z, 'XData', [p_curr(1), ez_w(1)], 'YData', [p_curr(2), ez_w(2)], 'ZData', [p_curr(3), ez_w(3)]);

    E_now_J = sd.energy.E_elec_cum_J(ki);
    hud_str = sprintf('Time:   %.2f s\nEnergy: %.1f J', sd.t(ki), E_now_J);
    set(sc.h_text, 'String', hud_str);
end
