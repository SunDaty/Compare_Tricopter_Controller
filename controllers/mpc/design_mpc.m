function ctrl = design_mpc(plant, p)
% DESIGN_MPC Synthesize offset-free constrained Linear MPC (closed-loop paradigm)
% and 16-state disturbance-augmented discrete Kalman predictor for 6-DOF Tricopter.
%
% Formulation (ert.tlc / ARM Cortex-M ready via mpcActiveSetSolver):
%   - Prediction step T_mpc = 0.02 s (50 Hz), Np = 35 (0.70 s), 6 move-blocked perturbations
%     blk_lens = [1 1 2 3 4 5] spanning 16 steps (0.32 s) -> 24 control vars + 3 decoupled slacks
%   - Closed-loop paradigm: u_{k+i} = u_ss - K_inf * dx_{k+i} + c_i  (c_i = v_b on block b, 0 for i >= 16)
%     By DARE orthogonality, infinite-horizon cost yields an exact block-diagonal,
%     well-conditioned SPD Hessian H = blkdiag(2*m_b*(R + B'*P*B), 2*rho_du, 2*rho_att, 2*rho_r).
%   - Explicit inequality constraints (A_ineq * z <= b_ineq, 143 rows, 27 vars):
%       1) Hard actuator amplitude: u_min <= u_{k_b} <= u_max              (48 rows, always feasible)
%       2) Soft slew-rate limits  : |u_{k_b} - u_{k_{b-1}}| <= du_b + s_du (48 rows)
%       3) Soft attitude envelope : |phi_k|, |theta_k| <= att_max + s_att  (32 rows, 20 deg)
%       4) Soft yaw-rate envelope : |r_k| <= r_max + s_r                   (12 rows, 3.2 rad/s)
%       5) Slack non-negativity   : [eps_du; eps_att; eps_r] >= 0          ( 3 rows)
%   - 16-state disturbance-augmented Kalman predictor (ts = 0.01 s):
%     estimates [x (12); d_a (4)] where d_a = [d_ax; d_ay; d_az; d_rdot] rejects
%     constant mass/trim offsets with zero steady-state error and zero windup.
%
% Usage:
%   p     = tricopter_params();
%   plant = tricopter_linear_model(p);
%   ctrl  = design_mpc(plant, p);

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end
    if nargin < 1 || isempty(plant)
        plant = tricopter_linear_model(p);
    end

    %% 1. MPC Horizon, Move Blocking, Rate, Attitude & Yaw-Rate Constraints
    T_mpc    = 0.02;                              % MPC execution period [s] (50 Hz = 2*ts)
    Np       = 35;                                % Prediction horizon steps (0.70 s lookahead)
    blk_lens = [1, 1, 2, 3, 4, 5];                % 6 blocks spanning M = 16 steps (0.32 s)
    Nc       = numel(blk_lens);                   % 6 free block perturbations
    M_ctrl   = sum(blk_lens);                     % 16 active prediction steps
    k_blk    = [0, cumsum(blk_lens(1:end-1))];    % Block start indices [0 1 2 4 7 11]
    nu       = 4;
    nx       = 12;
    n_c      = nu * Nc;                           % 24 free move perturbations
    n_s      = 3;                                 % 3 decoupled slacks: [eps_du; eps_att; eps_r]
    n_z      = n_c + n_s;                         % 27 decision variables

    att_max  = deg2rad(20.0);                     % Soft Roll/Pitch tilt limit [rad] (20 deg)
    r_max    = 3.2;                               % Soft yaw-rate limit [rad/s] (~183 deg/s)
    du_max   = [6.0; 0.55; 0.55; deg2rad(7.0)];   % Max slew rate per T_mpc step [N, Nm, Nm, rad]
    k_att    = [2, 4, 6, 9, 12, 16, 20, 24];      % 8 attitude check instants (0.04..0.48 s)
    k_r      = [2, 4, 6, 9, 12, 16];              % 6 yaw-rate check instants (0.04..0.32 s)

    % Decoupled dimensionless quadratic & exact l1 slack penalties
    rho_q    = [5.0e3, 8.0e4, 4.0e4];             % [slew-rate, attitude, yaw-rate]
    rho_l    = [1.0e2, 8.0e2, 4.0e2];

    %% 2. Discretized Prediction Model at T_mpc & Infinite-Horizon Terminal Cost (DARE)
    sys_m = c2d(plant.sys_c, T_mpc, 'zoh');
    [Ad_m, Bd_m] = ssdata(sys_m);

    % Balanced tuning: faster than LQI (ts <= 3.2 s across Nominal/Thesis/Yaw90), crisp margins
    Q_mpc = diag([80 80 130  48 48 42  18 18 24  2.4 2.4 2.6]);
    R_mpc = diag([1.3, 34.0, 34.0, 22.0]);

    [K_inf, P_inf, E_mpc] = dlqr(Ad_m, Bd_m, Q_mpc, R_mpc);
    Phi = Ad_m - Bd_m * K_inf;

    %% 3. Exact Block-Diagonal Condensed Hessian & Pre-Inverted Cholesky Factor
    M_wc = R_mpc + Bd_m' * P_inf * Bd_m;
    W_c  = 0.5 * (M_wc + M_wc');
    H_c  = zeros(n_c, n_c);
    for b = 1:Nc
        cols = ((b - 1) * nu + 1):(b * nu);
        H_c(cols, cols) = 2.0 * blk_lens(b) * W_c;
    end
    H    = blkdiag(H_c, diag(2.0 * rho_q));
    L_ch = chol(H, 'lower');
    Linv = L_ch \ eye(n_z);
    f_qp = [zeros(n_c, 1); rho_l(:)];

    %% 4. Roll Out Closed-Loop State & Input Sensitivity Matrices (Move-Blocked)
    % Map step i (0..M_ctrl-1) -> block index b (1..Nc)
    step_to_blk = zeros(1, M_ctrl);
    ptr_s = 1;
    for b = 1:Nc
        step_to_blk(ptr_s:(ptr_s + blk_lens(b) - 1)) = b;
        ptr_s = ptr_s + blk_lens(b);
    end

    % dx_{i} = Gx{i+1} * dx0 + Gc{i+1} * V,   i = 0 .. Np
    Gx = cell(Np + 1, 1);
    Gc = cell(Np + 1, 1);
    Gx{1} = eye(nx);
    Gc{1} = zeros(nx, n_c);

    for i = 0:(Np - 1)
        Gx{i + 2} = Phi * Gx{i + 1};
        Gc_next   = Phi * Gc{i + 1};
        if i < M_ctrl
            b = step_to_blk(i + 1);
            cols = ((b - 1) * nu + 1):(b * nu);
            Gc_next(:, cols) = Gc_next(:, cols) + Bd_m;
        end
        Gc{i + 2} = Gc_next;
    end

    % u_{k_b} = u_ss + Mux{b} * dx0 + Muc{b} * V  (block lower-triangular with I_4 diagonal!)
    Mux = cell(Nc, 1);
    Muc = cell(Nc, 1);
    for b = 1:Nc
        kk  = k_blk(b);
        E_b = zeros(nu, n_c);
        E_b(:, ((b - 1) * nu + 1):(b * nu)) = eye(nu);
        Mux{b} = -K_inf * Gx{kk + 1};
        Muc{b} = -K_inf * Gc{kk + 1} + E_b;
    end

    %% 5. Assemble Constant Linear Inequality System: A_ineq * z <= b_ineq
    % b_ineq = b_const + B_dx*dx0 + B_uss*u_ss + B_uprev*u_prev + B_attss*[phi_ss; theta_ss]
    n_amp  = 2 * nu * Nc;                    % 48
    n_rate = 2 * nu * Nc;                    % 48
    n_att  = 4 * numel(k_att);               % 32
    n_yawr = 2 * numel(k_r);                 % 12
    n_ineq = n_amp + n_rate + n_att + n_yawr + n_s; % 143

    s_du_col  = n_c + 1;
    s_att_col = n_c + 2;
    s_r_col   = n_c + 3;

    A_ineq  = zeros(n_ineq, n_z);
    b_const = zeros(n_ineq, 1);
    B_dx    = zeros(n_ineq, nx);
    B_uss   = zeros(n_ineq, nu);
    B_uprev = zeros(n_ineq, nu);
    B_attss = zeros(n_ineq, 2);

    r_ptr = 0;

    % 5a) Hard Input Amplitude at block starts k_blk (guaranteed feasible for any dx0)
    for b = 1:Nc
        % Upper: u_{k_b} <= u_max
        idx = (r_ptr + 1):(r_ptr + nu);
        A_ineq(idx, 1:n_c) =  Muc{b};
        b_const(idx)       =  p.u_max;
        B_uss(idx, :)      = -eye(nu);
        B_dx(idx, :)       = -Mux{b};
        r_ptr = r_ptr + nu;

        % Lower: -u_{k_b} <= -u_min
        idx = (r_ptr + 1):(r_ptr + nu);
        A_ineq(idx, 1:n_c) = -Muc{b};
        b_const(idx)       = -p.u_min;
        B_uss(idx, :)      =  eye(nu);
        B_dx(idx, :)       =  Mux{b};
        r_ptr = r_ptr + nu;
    end

    % 5b) Soft Input Slew-Rate (own slack eps_du): |u_{k_b} - u_{k_{b-1}}| <= du_b * (1 + eps_du)
    for b = 1:Nc
        if b == 1
            du_b = du_max;
            dMuc = Muc{1};
            dMux = Mux{1};
            idx = (r_ptr + 1):(r_ptr + nu);
            A_ineq(idx, 1:n_c)    =  dMuc;
            A_ineq(idx, s_du_col) = -du_b;
            b_const(idx)          =  du_b;
            B_uss(idx, :)         = -eye(nu);
            B_uprev(idx, :)       =  eye(nu);
            B_dx(idx, :)          = -dMux;
            r_ptr = r_ptr + nu;

            idx = (r_ptr + 1):(r_ptr + nu);
            A_ineq(idx, 1:n_c)    = -dMuc;
            A_ineq(idx, s_du_col) = -du_b;
            b_const(idx)          =  du_b;
            B_uss(idx, :)         =  eye(nu);
            B_uprev(idx, :)       = -eye(nu);
            B_dx(idx, :)          =  dMux;
            r_ptr = r_ptr + nu;
        else
            dt_steps = k_blk(b) - k_blk(b - 1);
            du_b = du_max * dt_steps;
            dMuc = Muc{b} - Muc{b - 1};
            dMux = Mux{b} - Mux{b - 1};
            idx = (r_ptr + 1):(r_ptr + nu);
            A_ineq(idx, 1:n_c)    =  dMuc;
            A_ineq(idx, s_du_col) = -du_b;
            b_const(idx)          =  du_b;
            B_dx(idx, :)          = -dMux;
            r_ptr = r_ptr + nu;

            idx = (r_ptr + 1):(r_ptr + nu);
            A_ineq(idx, 1:n_c)    = -dMuc;
            A_ineq(idx, s_du_col) = -du_b;
            b_const(idx)          =  du_b;
            B_dx(idx, :)          =  dMux;
            r_ptr = r_ptr + nu;
        end
    end

    % 5c) Soft Attitude Envelope (own slack eps_att [rad]): |phi_k|, |theta_k| <= att_max + eps_att
    for j = 1:numel(k_att)
        kk = k_att(j);
        % phi (state 4)
        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, 1:n_c)     =  Gc{kk + 1}(4, :);
        A_ineq(r_ptr, s_att_col) = -1.0;
        b_const(r_ptr)           =  att_max;
        B_attss(r_ptr, 1)        = -1.0;
        B_dx(r_ptr, :)           = -Gx{kk + 1}(4, :);

        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, 1:n_c)     = -Gc{kk + 1}(4, :);
        A_ineq(r_ptr, s_att_col) = -1.0;
        b_const(r_ptr)           =  att_max;
        B_attss(r_ptr, 1)        =  1.0;
        B_dx(r_ptr, :)           =  Gx{kk + 1}(4, :);

        % theta (state 5)
        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, 1:n_c)     =  Gc{kk + 1}(5, :);
        A_ineq(r_ptr, s_att_col) = -1.0;
        b_const(r_ptr)           =  att_max;
        B_attss(r_ptr, 2)        = -1.0;
        B_dx(r_ptr, :)           = -Gx{kk + 1}(5, :);

        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, 1:n_c)     = -Gc{kk + 1}(5, :);
        A_ineq(r_ptr, s_att_col) = -1.0;
        b_const(r_ptr)           =  att_max;
        B_attss(r_ptr, 2)        =  1.0;
        B_dx(r_ptr, :)           =  Gx{kk + 1}(5, :);
    end

    % 5d) Soft Yaw-Rate Envelope (own slack eps_r [rad/s]): |r_k| <= r_max + eps_r
    for j = 1:numel(k_r)
        kk = k_r(j);
        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, 1:n_c)   =  Gc{kk + 1}(12, :);
        A_ineq(r_ptr, s_r_col) = -1.0;
        b_const(r_ptr)         =  r_max;
        B_dx(r_ptr, :)         = -Gx{kk + 1}(12, :);

        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, 1:n_c)   = -Gc{kk + 1}(12, :);
        A_ineq(r_ptr, s_r_col) = -1.0;
        b_const(r_ptr)         =  r_max;
        B_dx(r_ptr, :)         =  Gx{kk + 1}(12, :);
    end

    % 5e) Slack Non-Negativity: -[eps_du; eps_att; eps_r] <= 0
    for s = 1:n_s
        r_ptr = r_ptr + 1;
        A_ineq(r_ptr, n_c + s) = -1.0;
        b_const(r_ptr)         =  0.0;
    end
    assert(r_ptr == n_ineq, 'MPC inequality row count mismatch.');

    %% 6. 16-State Disturbance-Augmented Discrete Kalman Predictor (ts = 0.01 s)
    % d_a = [d_ax; d_ay; d_az; d_rdot] acts on [vx, vy, vz, r] (Earth horizontal for x, y)
    B_dc = zeros(12, 4);
    B_dc(7, 1)  = 1.0;
    B_dc(8, 2)  = 1.0;
    B_dc(9, 3)  = 1.0;
    B_dc(12, 4) = 1.0;

    sys_aug_c = ss(plant.A, [plant.B, B_dc], eye(12), zeros(12, 8));
    sys_aug_d = c2d(sys_aug_c, p.ts, 'zoh');
    [~, B_comb] = ssdata(sys_aug_d);
    Bd_dist = B_comb(:, 5:8);

    A_obs = [plant.Ad, Bd_dist; zeros(4, 12), eye(4)];
    B_obs = [plant.Bd; zeros(4, 4)];
    C_obs = [eye(12), zeros(12, 4)];

    rank_obsv_aug = rank(obsv(A_obs, C_obs));
    assert(rank_obsv_aug == 16, 'Augmented 16-state disturbance observer must be observable.');

    Rn   = diag(p.sig_meas.^2);
    Qn_x = [5e-5 5e-5 5e-5  2e-5 2e-5 2e-5  5e-4 5e-4 5e-4  3e-4 3e-4 3e-4];
    Qn_d = [2.5e-4 2.5e-4 2.0e-3 8.0e-4];
    Qn_obs = diag([Qn_x, Qn_d]);

    [L_curr_obs, P_obs, E_obs] = dlqe(A_obs, eye(16), C_obs, Qn_obs, Rn);
    L_pred_obs = A_obs * L_curr_obs;
    A_kal_obs  = A_obs - L_pred_obs * C_obs;

    %% 7. Unconstrained Linear Closed-Loop Stability & Robustness Margins
    % Linearized steady-state disturbance compensation map: u = -K_z * [x_hat; d_hat]
    M_ud = zeros(4, 4);
    M_ud(1, 3) = -p.m;
    M_ud(4, 4) = -1.0 / plant.B(12, 4);

    M_xd = zeros(12, 4);
    M_xd(5, 1) = -1.0 / p.g;
    M_xd(4, 2) =  1.0 / p.g;
    M_xd(4, 4) = (p.F_hover_tail / (p.m * p.g)) * M_ud(4, 4);

    K_z      = [K_inf, -(M_ud + K_inf * M_xd)];
    K_ctrl_d = ss(A_kal_obs - B_obs * K_z, L_pred_obs, -K_z, zeros(4, 12), p.ts);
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
        L_ch   = lft(L_in([ch, others], [ch, others]), -eye(3));
        am     = allmargin(L_ch);

        gm_dB  = 20 * log10(am.GainMargin);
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

    %% 8. Output Struct
    ctrl.T_mpc         = T_mpc;
    ctrl.Np            = Np;
    ctrl.Nc            = Nc;
    ctrl.blk_lens      = blk_lens;
    ctrl.M_ctrl        = M_ctrl;
    ctrl.n_z           = n_z;
    ctrl.n_ineq        = n_ineq;
    ctrl.att_max       = att_max;
    ctrl.r_max         = r_max;
    ctrl.du_max        = du_max;
    ctrl.k_att         = k_att;
    ctrl.k_r           = k_r;
    ctrl.rho_q         = rho_q;
    ctrl.rho_l         = rho_l;
    ctrl.Q_mpc         = Q_mpc;
    ctrl.R_mpc         = R_mpc;
    ctrl.Ad_m          = Ad_m;
    ctrl.Bd_m          = Bd_m;
    ctrl.K_inf         = K_inf;
    ctrl.P_inf         = P_inf;
    ctrl.E_mpc         = E_mpc;
    ctrl.H             = H;
    ctrl.Linv          = Linv;
    ctrl.f_qp          = f_qp;
    ctrl.A_ineq        = A_ineq;
    ctrl.b_const       = b_const;
    ctrl.B_dx          = B_dx;
    ctrl.B_uss         = B_uss;
    ctrl.B_uprev       = B_uprev;
    ctrl.B_attss       = B_attss;
    ctrl.cond_H        = cond(H);
    ctrl.p_mpc_eq      = [p.m; p.g; p.F_hover_tail; plant.B(12, 4)];

    ctrl.A_obs         = A_obs;
    ctrl.B_obs         = B_obs;
    ctrl.C_obs         = C_obs;
    ctrl.Qn_obs        = Qn_obs;
    ctrl.Rn            = Rn;
    ctrl.L_curr_obs    = L_curr_obs;
    ctrl.P_obs         = P_obs;
    ctrl.E_obs         = E_obs;
    ctrl.L_pred_obs    = L_pred_obs;
    ctrl.A_kal_obs     = A_kal_obs;
    ctrl.rank_obsv_aug = rank_obsv_aug;
    ctrl.margins       = margins;
end
