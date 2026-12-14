function ctrl = design_lqi(plant, p)
% DESIGN_LQI Compute discrete LQI gains, Back-Calculation Anti-Windup, and Kalman Predictor.
%
% Usage:
%   p = tricopter_params();
%   plant = tricopter_linear_model(p);
%   ctrl = design_lqi(plant, p);

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end
    if nargin < 1 || isempty(plant)
        plant = tricopter_linear_model(p);
    end

    %% 1. Discrete LQI Gain Synthesis
    Q_x   = diag([60 60 120  40 40 40  15 15 20  2.0 2.0 2.0]);
    Q_i   = diag([120 120 250 80]);
    Q_lqi = blkdiag(Q_x, Q_i);
    R_lqi = diag([1.5, 50.0, 50.0, 25.0]);

    [K_lqi, S_lqi, E_lqi] = lqi(plant.sys_d_track, Q_lqi, R_lqi);
    K_x = K_lqi(:, 1:12);
    K_i = K_lqi(:, 13:16);

    %% 2. Back-Calculation Anti-Windup Gain
    % Integrator update: x_i[k+1] = x_i[k] + ts * (e[k] + K_aw * (u_sat[k] - u_raw[k]))
    % Since u_raw = -K_x*x_hat - K_i*x_i, K_aw = -(1/T_aw)*inv(K_i) drives u_raw toward u_sat.
    T_aw = 0.2;
    K_aw = -(1 / T_aw) * inv(K_i);

    %% 3. Discrete Kalman Predictor (LQE)
    Rn = diag(p.sig_meas.^2);
    Qn = diag([5e-5 5e-5 5e-5  2e-5 2e-5 2e-5  5e-4 5e-4 5e-4  3e-4 3e-4 3e-4]);

    [L_current, P_lqe, E_lqe] = dlqe(plant.Ad, eye(12), plant.Cd, Qn, Rn);
    L_pred   = plant.Ad * L_current;
    A_kalman = plant.Ad - L_pred * plant.Cd;

    %% 4. Closed-Loop Stability & Robustness Margins (y_meas Integrator + Kalman + LQI)
    Ac_ctrl = [A_kalman - plant.Bd * K_x, -plant.Bd * K_i;
               zeros(4, 12),               eye(4)];
    Bc_ctrl = [L_pred; -p.ts * plant.C_track];
    Cc_ctrl = [-K_x, -K_i];
    Dc_ctrl = zeros(4, 12);

    K_ctrl_d = ss(Ac_ctrl, Bc_ctrl, Cc_ctrl, Dc_ctrl, p.ts);
    L_in     = -K_ctrl_d * plant.sys_d;
    S_in     = feedback(eye(4), L_in);
    T_in     = feedback(L_in, eye(4));

    margins.S_inf    = norm(S_in, inf);
    margins.S_inf_dB = 20 * log10(margins.S_inf);
    margins.T_inf    = norm(T_in, inf);
    margins.T_inf_dB = 20 * log10(margins.T_inf);
    margins.channels = struct('name', {}, 'GM_up_dB', {}, 'PM_deg', {}, ...
                              'Wcg_rad_s', {}, 'Wcp_rad_s', {}, 'DelayMargin_ms', {});

    ch_names = {'dT (Thrust)', 'Mx (Roll)', 'My (Pitch)', 'alpha (Tail Servo)'};
    for ch = 1:4
        others = setdiff(1:4, ch);
        L_ch = lft(L_in([ch, others], [ch, others]), -eye(3));
        am = allmargin(L_ch);

        gm_dB = 20 * log10(am.GainMargin);
        gm_pos = gm_dB(gm_dB > 0 & isfinite(gm_dB));
        if isempty(gm_pos)
            gm_up = max(gm_dB);
        else
            gm_up = min(gm_pos);
        end

        [pm_min, idx_pm] = min(am.PhaseMargin);
        wcp = NaN;
        if ~isempty(am.PMFrequency)
            wcp = am.PMFrequency(idx_pm);
        end

        wcg = NaN;
        if ~isempty(am.GMFrequency)
            pos_idx = find(gm_dB > 0 & isfinite(gm_dB), 1, 'first');
            if ~isempty(pos_idx)
                wcg = am.GMFrequency(pos_idx);
            end
        end

        dm_ms = min(am.DelayMargin) * p.ts * 1000;

        margins.channels(ch).name           = ch_names{ch};
        margins.channels(ch).GM_up_dB       = gm_up;
        margins.channels(ch).PM_deg         = pm_min;
        margins.channels(ch).Wcg_rad_s      = wcg;
        margins.channels(ch).Wcp_rad_s      = wcp;
        margins.channels(ch).DelayMargin_ms = dm_ms;
    end

    %% 5. Output Struct
    ctrl.Q_x       = Q_x;
    ctrl.Q_i       = Q_i;
    ctrl.Q_lqi     = Q_lqi;
    ctrl.R_lqi     = R_lqi;
    ctrl.K_lqi     = K_lqi;
    ctrl.S_lqi     = S_lqi;
    ctrl.E_lqi     = E_lqi;
    ctrl.K_x       = K_x;
    ctrl.K_i       = K_i;
    ctrl.T_aw      = T_aw;
    ctrl.K_aw      = K_aw;
    ctrl.Qn        = Qn;
    ctrl.Rn        = Rn;
    ctrl.L_current = L_current;
    ctrl.P_lqe     = P_lqe;
    ctrl.E_lqe     = E_lqe;
    ctrl.L_pred    = L_pred;
    ctrl.A_kalman  = A_kalman;
    ctrl.margins   = margins;
end
