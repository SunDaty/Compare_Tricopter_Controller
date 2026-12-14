function metrics = evaluate_metrics(t, y_track, r_track, u_sat, x_true, t_step, title_str, ch_names, traj_info)
% EVALUATE_METRICS Compute standardized Table 1.3 and trajectory-tracking metrics.
%
% Inputs:
%   t         : Nx1 time vector [s]
%   y_track   : Nx4 true tracked outputs ([x, y, z, psi] or [z, phi, theta, psi])
%   r_track   : Nx4 reference trajectories
%   u_sat     : Nx4 saturated actuator signals [dT, Mx, My, alpha]
%   x_true    : Nx12 full true state trajectory
%   t_step    : Step/evaluation start time [s]
%   title_str : Optional header string; if provided, prints formatted summary table.
%   ch_names  : Optional 1x4 cellstr of channel names
%   traj_info : Optional struct from generate_reference_trajectory

    if nargin < 6 || isempty(t_step)
        t_step = 0;
    end
    if nargin < 9 || isempty(traj_info)
        traj_info = struct('task_type', 'step');
    end

    idx0 = find(t >= t_step, 1, 'first');
    if isempty(idx0)
        idx0 = 1;
    end

    t_seg    = t(idx0:end) - t(idx0);
    n_total  = numel(t);
    tail_idx = max(1, floor(0.9 * n_total)):n_total;

    if nargin < 8 || isempty(ch_names)
        ch_names = {'X (m)', 'Y (m)', 'Z (m)', 'Yaw (rad)'};
    end
    channels = struct('name', {}, 'r_final', {}, 'rise_time_s', {}, ...
                      'settling_time_s', {}, 'overshoot_pct', {}, ...
                      'steady_state_err', {}, 'ess_pct', {}, 'rmse', {}, ...
                      'active_step', {}, 'pass_spec', {});

    for c = 1:4
        y_init   = y_track(idx0, c);
        r_init   = r_track(1, c);
        r_final  = r_track(end, c);
        cmd_step = r_final - r_init;
        delta_r  = r_final - y_init;
        y_seg    = y_track(idx0:end, c);
        r_seg    = r_track(idx0:end, c);

        ess_abs = abs(mean(y_track(tail_idx, c)) - r_final);
        rmse    = sqrt(mean((y_seg - r_seg).^2));

        if abs(cmd_step) >= 1e-6 && abs(delta_r) >= 1e-6
            active_step = true;
            y_norm = (y_seg - y_init) / delta_r;

            i10 = find(y_norm >= 0.10, 1, 'first');
            i90 = find(y_norm >= 0.90, 1, 'first');
            if ~isempty(i10) && ~isempty(i90)
                tr = t_seg(i90) - t_seg(i10);
            else
                tr = NaN;
            end

            os_pct = max(0, (max(y_norm) - 1.0) * 100);

            out_band = find(abs(y_seg - r_final) > 0.02 * abs(delta_r), 1, 'last');
            if isempty(out_band)
                ts_2 = 0.0;
            elseif out_band < numel(t_seg)
                ts_2 = t_seg(out_band + 1);
            else
                ts_2 = NaN;
            end

            ess_pct   = (ess_abs / abs(delta_r)) * 100;
            pass_chan = isfinite(ts_2) && (ts_2 <= 3.5) && (os_pct <= 5.0) && (ess_pct <= 2.0);
        else
            active_step = false;
            tr          = NaN;
            ts_2        = NaN;
            os_pct      = NaN;
            ess_abs     = max(abs(y_track(tail_idx, c) - r_final));
            ess_pct     = NaN;
            pass_chan   = (ess_abs <= 0.02);
        end

        channels(c).name             = ch_names{c};
        channels(c).r_final          = r_final;
        channels(c).rise_time_s      = tr;
        channels(c).settling_time_s  = ts_2;
        channels(c).overshoot_pct    = os_pct;
        channels(c).steady_state_err = ess_abs;
        channels(c).ess_pct          = ess_pct;
        channels(c).rmse             = rmse;
        channels(c).active_step      = active_step;
        channels(c).pass_spec        = pass_chan;
    end

    peak_dT_N      = max(abs(u_sat(:, 1)));
    peak_Mx_Nm     = max(abs(u_sat(:, 2)));
    peak_My_Nm     = max(abs(u_sat(:, 3)));
    peak_alpha_deg = rad2deg(max(abs(u_sat(:, 4))));

    peak_phi_deg   = rad2deg(max(abs(x_true(:, 4))));
    peak_theta_deg = rad2deg(max(abs(x_true(:, 5))));

    servo_ok     = (peak_alpha_deg <= 30.0 + 1e-6);
    overall_pass = all([channels.pass_spec]) && servo_ok;

    %% Trajectory-Level 3D Tracking Metrics (for 'setpoint', 'circle', or 3D 'step')
    is_3d_track = isequal(ch_names{1}, 'X (m)');
    if is_3d_track
        eval_t0 = t_step;
        if isfield(traj_info, 'eval_start_t') && ~isempty(traj_info.eval_start_t)
            eval_t0 = traj_info.eval_start_t;
        end
        i_ev = find(t >= eval_t0, 1, 'first');
        if isempty(i_ev), i_ev = 1; end

        pos_err      = y_track(i_ev:end, 1:3) - r_track(i_ev:end, 1:3);
        pos_dist     = sqrt(sum(pos_err.^2, 2));
        rmse_3d      = sqrt(mean(pos_dist.^2));
        max_err_3d   = max(pos_dist);
        final_err_3d = mean(sqrt(sum((y_track(tail_idx, 1:3) - r_track(tail_idx, 1:3)).^2, 2)));
        alt_rmse     = sqrt(mean(pos_err(:, 3).^2));

        if isfield(traj_info, 'task_type') && strcmpi(traj_info.task_type, 'circle')
            r_true    = hypot(y_track(i_ev:end, 1), y_track(i_ev:end, 2));
            r_ref_rad = hypot(r_track(i_ev:end, 1), r_track(i_ev:end, 2));
            radial_rmse = sqrt(mean((r_true - r_ref_rad).^2));
        else
            radial_rmse = NaN;
        end
    else
        rmse_3d      = channels(1).rmse;
        max_err_3d   = max(abs(y_track(idx0:end, 1) - r_track(idx0:end, 1)));
        final_err_3d = channels(1).steady_state_err;
        alt_rmse     = channels(1).rmse;
        radial_rmse  = NaN;
    end

    metrics.channels       = channels;
    metrics.peak_dT_N      = peak_dT_N;
    metrics.peak_Mx_Nm     = peak_Mx_Nm;
    metrics.peak_My_Nm     = peak_My_Nm;
    metrics.peak_alpha_deg = peak_alpha_deg;
    metrics.peak_phi_deg   = peak_phi_deg;
    metrics.peak_theta_deg = peak_theta_deg;
    metrics.servo_ok       = servo_ok;
    metrics.overall_pass   = overall_pass;
    metrics.rmse_3d        = rmse_3d;
    metrics.max_err_3d     = max_err_3d;
    metrics.final_err_3d   = final_err_3d;
    metrics.alt_rmse       = alt_rmse;
    metrics.radial_rmse    = radial_rmse;

    if nargin >= 7 && ~isempty(title_str)
        fprintf('\n================ %s ================\n', title_str);
        fprintf('%-10s | %7s | %7s | %7s | %8s | %8s | %6s\n', ...
            'Channel', 'Target', 'tr (s)', 'ts (s)', 'POT (%)', 'ess_abs', 'Status');
        fprintf('-------------------------------------------------------------------------\n');
        for c = 1:4
            ch = channels(c);
            st = 'FAIL';
            if ch.pass_spec, st = 'PASS'; end
            fprintf('%-10s | %7.3f | %7.2f | %7.2f | %8.2f | %8.4f | %6s\n', ...
                ch.name, ch.r_final, ch.rise_time_s, ch.settling_time_s, ...
                ch.overshoot_pct, ch.steady_state_err, st);
        end
        fprintf('-------------------------------------------------------------------------\n');
        fprintf('Trajectory 3D: 3D RMSE = %.4f m, Max Err = %.4f m, Final Err = %.4f m, Alt RMSE = %.4f m', ...
            rmse_3d, max_err_3d, final_err_3d, alt_rmse);
        if isfinite(radial_rmse)
            fprintf(', Radial RMSE = %.4f m', radial_rmse);
        end
        fprintf('\n');
        fprintf('Peak Control : |dT|=%.2f N, |Mx|=%.3f N.m, |My|=%.3f N.m, |alpha|=%.2f deg (limit 30 deg)\n', ...
            peak_dT_N, peak_Mx_Nm, peak_My_Nm, peak_alpha_deg);
        fprintf('Peak Attitude: |phi|=%.2f deg, |theta|=%.2f deg | Overall Table 1.3: %s\n', ...
            peak_phi_deg, peak_theta_deg, ternary_label(overall_pass, 'PASS', 'CHECK'));
    end
end

function s = ternary_label(cond, a, b)
    if cond
        s = a;
    else
        s = b;
    end
end
