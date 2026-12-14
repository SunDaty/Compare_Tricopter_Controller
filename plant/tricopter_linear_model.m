function plant = tricopter_linear_model(p)
% TRICOPTER_LINEAR_MODEL Build continuous and ZOH-discretized hover state-space models.
%
% State x (12x1): [x, y, z, phi, theta, psi, vx, vy, vz, p, q, r]'
% Input u (4x1) : [dT, Mx, My, alpha]' (perturbations around hover)

    if nargin < 1 || isempty(p)
        p = tricopter_params();
    end

    %% Continuous-Time Linearized Dynamics Around Hover
    A = zeros(12, 12);
    A(1, 7)  = 1;
    A(2, 8)  = 1;
    A(3, 9)  = 1;
    A(4, 10) = 1;
    A(5, 11) = 1;
    A(6, 12) = 1;
    A(7, 5)  =  p.g;   % ddx =  g * theta
    A(8, 4)  = -p.g;   % ddy = -g * phi

    B = zeros(12, 4);
    B(9, 1)  =  1 / p.m;
    B(10, 2) =  1 / p.Ix;
    B(11, 3) =  1 / p.Iy;
    B(8, 4)  =  p.F_hover_tail / p.m;
    % Tail rotor located at r_x = -L: lateral thrust +Fy produces -L*Fy yaw moment
    B(12, 4) = -(p.F_hover_tail * p.L) / p.Iz;

    C = eye(12);
    D = zeros(12, 4);

    sys_c = ss(A, B, C, D);
    sys_d = c2d(sys_c, p.ts, 'zoh');
    [Ad, Bd, Cd, Dd] = ssdata(sys_d);

    %% Tracked Outputs: [X, Y, Z, Yaw]
    C_track = zeros(4, 12);
    C_track(1, 1) = 1;
    C_track(2, 2) = 1;
    C_track(3, 3) = 1;
    C_track(4, 6) = 1;
    D_track = zeros(4, 4);

    sys_d_track = ss(Ad, Bd, C_track, D_track, p.ts);

    %% Structural Checks
    rank_ctrb = rank(ctrb(A, B));
    rank_obsv = rank(obsv(A, C));
    A_aug     = [Ad, zeros(12, 4); -C_track * p.ts, eye(4)];
    B_aug     = [Bd; zeros(4, 4)];
    rank_ctrb_aug = rank(ctrb(A_aug, B_aug));

    %% Output Struct
    plant.A             = A;
    plant.B             = B;
    plant.C             = C;
    plant.D             = D;
    plant.Ad            = Ad;
    plant.Bd            = Bd;
    plant.Cd            = Cd;
    plant.Dd            = Dd;
    plant.C_track       = C_track;
    plant.D_track       = D_track;
    plant.sys_c         = sys_c;
    plant.sys_d         = sys_d;
    plant.sys_d_track   = sys_d_track;
    plant.rank_ctrb     = rank_ctrb;
    plant.rank_obsv     = rank_obsv;
    plant.rank_ctrb_aug = rank_ctrb_aug;
end
