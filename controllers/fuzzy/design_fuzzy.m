function ctrl = design_fuzzy(varargin)
% DESIGN_FUZZY Load 49-rule Sugeno FIS, scaling gains, and optional PT1 LPF (100% model-free).
%
% Model-free controller for [Z, Roll (phi), Pitch (theta), Yaw (psi)] + outer XY position loop.
% Does NOT depend on plant state-space matrices (Ad, Bd).
%
% Usage:
%   ctrl = design_fuzzy();
%   ctrl = design_fuzzy(p);
%   ctrl = design_fuzzy('fuzzy_pd', p);     % Raw unfiltered Fuzzy PD (tau_f = 0)
%   ctrl = design_fuzzy('fuzzy_pd_lpf', p); % Fuzzy PD + discrete PT1 LPF (default)

    p        = [];
    mode_arg = 'fuzzy_pd_lpf';
    for k = 1:numel(varargin)
        arg = varargin{k};
        if isstruct(arg) && isfield(arg, 'u_min') && isfield(arg, 'ts')
            p = arg;
        elseif ischar(arg) || isstring(arg)
            mode_arg = lower(char(arg));
        end
    end
    if isempty(p)
        p = tricopter_params();
    end

    proj_root = setup_project();
    fis_path  = fullfile(proj_root, 'controllers', 'fuzzy', 'tricopter_sugeno_49.fis');
    if ~isfile(fis_path)
        [fis, fis_path] = build_fuzzy_fis();
    else
        fis = readfis(fis_path);
    end

    %% 1. Inner Loop Channel Scaling Gains for m = 1.5 kg & Physical -B(12,4)
    % Channel order: [Z, Roll (phi), Pitch (theta), Yaw (psi)]
    % C0(4) < 0 matches the physical negative tail-rotor yaw moment B(12,4) < 0.
    ctrl.Ce = [0.60; 0.70; 0.70;  0.70];
    ctrl.Cd = [0.50; 0.16; 0.16;  0.38];
    ctrl.C0 = [14.5; 1.40; 1.40; -0.45];

    %% 2. Cascaded Outer XY Position Loop Scaling Gains (100% Model-Free)
    % Maps body-frame horizontal position errors [e_xb; e_yb] -> [theta_cmd; phi_cmd].
    % +X acceleration requires +theta (+0.35 rad); +Y acceleration requires -phi (-0.35 rad).
    ctrl.Ce_xy = [0.65; 0.65];
    ctrl.Cd_xy = [0.85; 0.85];
    ctrl.C0_xy = [0.35; -0.35];

    %% 3. Discrete 1st-Order PT1 LPF Time Constants [s] (100% Model-Free)
    % Used to suppress high-frequency differentiation noise on sensor channels.
    ctrl.tau_f_raw    = zeros(4, 1);                  % Pure unfiltered Fuzzy PD [s]
    ctrl.tau_f_lpf    = [0.08; 0.03; 0.03; 0.05];     % Inner PT1 LPF [Z; Roll; Pitch; Yaw] [s]
    ctrl.tau_f_xy_raw = zeros(2, 1);                  % Pure unfiltered outer XY [s]
    ctrl.tau_f_xy_lpf = [0.12; 0.12];                 % Outer XY PT1 LPF [Xb; Yb] [s]

    if strcmp(mode_arg, 'fuzzy_pd') || strcmp(mode_arg, 'raw')
        ctrl.tau_f    = ctrl.tau_f_raw;
        ctrl.tau_f_xy = ctrl.tau_f_xy_raw;
        ctrl.use_lpf  = false;
    else
        ctrl.tau_f    = ctrl.tau_f_lpf;
        ctrl.tau_f_xy = ctrl.tau_f_xy_lpf;
        ctrl.use_lpf  = true;
    end

    %% 4. Output Struct
    ctrl.fis      = fis;
    ctrl.fis_path = fis_path;
    ctrl.ts       = p.ts;
end
