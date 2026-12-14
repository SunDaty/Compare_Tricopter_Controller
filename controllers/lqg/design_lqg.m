function ctrl = design_lqg(plant, p)
% DESIGN_LQG Compute discrete LQR gains and Kalman Predictor for Tricopter LQG.
%
% Uses identical state/control weights (Q_lqr = Q_x, R_lqr = R_lqi) and Kalman
% noise matrices (Qn, Rn) as design_lqi for direct apples-to-apples benchmarking.

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end
    if nargin < 1 || isempty(plant)
        plant = tricopter_linear_model(p);
    end

    %% 1. Discrete LQR Gain Synthesis
    Q_lqr = diag([60 60 120  40 40 40  15 15 20  2.0 2.0 2.0]);
    R_lqr = diag([1.5, 50.0, 50.0, 25.0]);

    [K_lqr, S_lqr, E_lqr] = dlqr(plant.Ad, plant.Bd, Q_lqr, R_lqr);

    % Maps tracked reference [X_ref; Y_ref; Z_ref; Yaw_ref] into 12-state vector
    M_ref = plant.C_track.';

    %% 2. Discrete Kalman Predictor (LQE)
    Rn = diag(p.sig_meas.^2);
    Qn = diag([5e-5 5e-5 5e-5  2e-5 2e-5 2e-5  5e-4 5e-4 5e-4  3e-4 3e-4 3e-4]);

    [L_current, P_lqe, E_lqe] = dlqe(plant.Ad, eye(12), plant.Cd, Qn, Rn);
    L_pred   = plant.Ad * L_current;
    A_kalman = plant.Ad - L_pred * plant.Cd;

    %% 3. Closed-Loop Stability & Robustness Margins
    Ac_ctrl = A_kalman - plant.Bd * K_lqr;
    Bc_ctrl = L_pred;
    Cc_ctrl = -K_lqr;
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

    %% 4. Output Struct
    ctrl.Q_lqr     = Q_lqr;
    ctrl.R_lqr     = R_lqr;
    ctrl.K_lqr     = K_lqr;
    ctrl.S_lqr     = S_lqr;
    ctrl.E_lqr     = E_lqr;
    ctrl.M_ref     = M_ref;
    ctrl.Qn        = Qn;
    ctrl.Rn        = Rn;
    ctrl.L_current = L_current;
    ctrl.P_lqe     = P_lqe;
    ctrl.E_lqe     = E_lqe;
    ctrl.L_pred    = L_pred;
    ctrl.A_kalman  = A_kalman;
    ctrl.margins   = margins;
end
