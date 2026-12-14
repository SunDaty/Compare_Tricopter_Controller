function [ref_traj, traj_info] = generate_reference_trajectory(task_type, ts, T_sim, cfg)
% GENERATE_REFERENCE_TRAJECTORY Build 4-channel Simulink timeseries references.
%
% Usage:
%   [ref_traj, info] = generate_reference_trajectory('step', 0.01, 10.0, struct('t_step', 0.5, 'r_step', [1;1;1;0.5]));
%   [ref_traj, info] = generate_reference_trajectory('setpoint', 0.01, 12.0, struct('target', [2;2;2;0]));
%   [ref_traj, info] = generate_reference_trajectory('circle', 0.01, 18.0, struct('z_alt', 2.0, 'radius', 1.5));
%
% Supported task_type values:
%   'step'     : Step from 0 to cfg.r_step (4x1) at t >= cfg.t_step
%   'setpoint' : Linear straight-line ramp from [0;0;0;0] to cfg.target (4x1), then hold
%   'circle'   : Smooth ascent/entry to (radius, 0, z_alt), then circular orbit at arbitrary z_alt

    if nargin < 1 || isempty(task_type)
        task_type = 'step';
    end
    if nargin < 2 || isempty(ts)
        ts = 0.01;
    end
    if nargin < 4 || isempty(cfg)
        cfg = struct();
    end

    t_type = lower(string(task_type));

    switch t_type
        case "step"
            if nargin < 3 || isempty(T_sim), T_sim = 10.0; end
            t_step = get_opt(cfg, 't_step', 0.5);
            r_step = get_opt(cfg, 'r_step', [1; 1; 1; 0.5]);
            r_step = r_step(:).';

            t_vec = (0:ts:T_sim).';
            r_mat = zeros(numel(t_vec), 4);
            r_mat(t_vec >= t_step, :) = repmat(r_step, sum(t_vec >= t_step), 1);

            traj_info.task_type    = 'step';
            traj_info.T_sim        = T_sim;
            traj_info.t_step       = t_step;
            traj_info.eval_start_t = t_step;
            traj_info.r_final      = r_step(:);
            traj_info.label        = sprintf('Step [%.2g, %.2g, %.2g, %.2g] at t=%.1fs', r_step, t_step);

        case "setpoint"
            if nargin < 3 || isempty(T_sim), T_sim = 12.0; end
            target   = get_opt(cfg, 'target',   [2.0; 2.0; 2.0; 0.0]);
            t_start  = get_opt(cfg, 't_start',  1.0);
            ramp_dur = get_opt(cfg, 'ramp_dur', 4.0);
            target   = target(:).';

            t_vec = (0:ts:T_sim).';
            s     = min(1.0, max(0.0, (t_vec - t_start) / max(1e-6, ramp_dur)));
            r_mat = s * target;

            traj_info.task_type    = 'setpoint';
            traj_info.T_sim        = T_sim;
            traj_info.t_step       = t_start;
            traj_info.ramp_dur     = ramp_dur;
            traj_info.eval_start_t = t_start;
            traj_info.r_final      = target(:);
            traj_info.label        = sprintf('Linear Setpoint [%.2g, %.2g, %.2g, %.2g]', target);

        case "circle"
            if nargin < 3 || isempty(T_sim), T_sim = 18.0; end
            z_alt    = get_opt(cfg, 'z_alt',    2.0);
            radius   = get_opt(cfg, 'radius',   1.5);
            period   = get_opt(cfg, 'period',   12.0);
            t_entry  = get_opt(cfg, 't_entry',  3.0);
            t_accel  = get_opt(cfg, 't_accel',  1.5);
            yaw_mode = lower(string(get_opt(cfg, 'yaw_mode', 'fixed')));

            if z_alt <= 0
                error('Circle altitude z_alt must be positive (received %.3f m).', z_alt);
            end

            t_vec = (0:ts:T_sim).';
            n_t   = numel(t_vec);
            r_mat = zeros(n_t, 4);
            w_c   = 2.0 * pi / max(1e-6, period);

            for k = 1:n_t
                tk = t_vec(k);
                if tk <= t_entry
                    % Smooth C1 cosine transition from [0,0,0] to [R, 0, z_alt]
                    s = 0.5 * (1.0 - cos(pi * tk / max(1e-6, t_entry)));
                    r_mat(k, 1) = radius * s;
                    r_mat(k, 2) = 0.0;
                    r_mat(k, 3) = z_alt * s;
                    r_mat(k, 4) = 0.0;
                else
                    tau = tk - t_entry;
                    if tau <= t_accel
                        th = w_c * (0.5 * (tau^2) / max(1e-6, t_accel));
                    else
                        th = w_c * (0.5 * t_accel + (tau - t_accel));
                    end
                    r_mat(k, 1) = radius * cos(th);
                    r_mat(k, 2) = radius * sin(th);
                    r_mat(k, 3) = z_alt;
                    if yaw_mode == "tangent"
                        r_mat(k, 4) = th + pi / 2;
                    else
                        r_mat(k, 4) = 0.0;
                    end
                end
            end

            traj_info.task_type      = 'circle';
            traj_info.T_sim          = T_sim;
            traj_info.t_step         = 0.0;
            traj_info.t_entry        = t_entry;
            traj_info.t_accel        = t_accel;
            traj_info.circle_start_t = t_entry + t_accel;
            traj_info.eval_start_t   = t_entry + t_accel;
            traj_info.z_alt          = z_alt;
            traj_info.radius         = radius;
            traj_info.period         = period;
            traj_info.r_final        = r_mat(end, :).';
            traj_info.label          = sprintf('3D Circle (Z=%.2f m, R=%.2f m, T=%.1f s)', z_alt, radius, period);

        otherwise
            error('Unknown task_type "%s". Choose step, setpoint, or circle.', task_type);
    end

    ref_traj = timeseries(r_mat, t_vec, 'Name', 'ref_traj');
end

function val = get_opt(s, name, default_val)
    if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
        val = s.(name);
    else
        val = default_val;
    end
end
