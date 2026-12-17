%% TRICOPTER 6-DOF CONTROL 
clc; clear; close all;
setup_project;

TASK_ID = 2; % 1: Step setpoint hover;     2: Round-trip circle

% Task 1 Parameters (Step + Hover settling observation):
SETPOINT_TARGET = [1.0; 1.0; 1.0; 0.5];  % [X; Y; Z; Yaw(rad)]

% Task 2 Parameters:
CIRCLE_ALT      = 2.0;   % Altitude (m)
CIRCLE_RADIUS   = 1.5;   % Orbit radius (m)
CIRCLE_PERIOD   = 10.0;  % Nominal 360-deg orbit period (s)

NOISE_ENABLE    = true; %  bat tat noise
FUZZY_USE_LPF   = true;  % low-pass filter for Fuzzy

% ========== RUN MODE ==========
%    'compare_task'  
%    'compare_pbl6'  
%    'lqg'           
%    'lqi'           
%    'fuzzy'         
%    'mpc'           
%    'benchmark'     
%    'thesis_export' 
RUN_MODE         = 'compare_pbl6';
SHOW_2D_PLOTS    = false;   % Display 2D plots
SHOW_3D          = true;   % Display 3D plots
ANIM_START_DELAY = 2.0;   
SHOW_IN_EXPORT   = false;

task_names = {'setpoint', 'circle'};
task_sc    = task_names{TASK_ID};

task_opts = struct( ...
    'mode',         'thesis', ...
    'lang',         'en', ...
    'angle_unit',   'deg', ...
    'show_3d',      false, ...
    'start_delay',  ANIM_START_DELAY, ...
    'noise_enable', double(NOISE_ENABLE), ...
    'target',       SETPOINT_TARGET, ...
    'z_alt',        CIRCLE_ALT, ...
    'radius',       CIRCLE_RADIUS, ...
    'period',       CIRCLE_PERIOD);
fuzzy_opts         = task_opts;
fuzzy_opts.use_lpf = FUZZY_USE_LPF;

switch lower(RUN_MODE)
    case {'compare_task', 'compare', 'compare_pbl6'}
        include_mpc = strcmpi(RUN_MODE, 'compare_pbl6');
        [sd_lqg, m_lqg] = run_lqg_sim(task_sc,   false, task_opts);
        [sd_lqi, m_lqi] = run_lqi_sim(task_sc,   false, task_opts);
        [sd_fpd, m_fpd] = run_fuzzy_sim(task_sc, false, fuzzy_opts);
        if include_mpc
            [sd_mpc, m_mpc] = run_mpc_sim(task_sc, false, task_opts);
            sd_all = {sd_lqg, sd_lqi, sd_fpd, sd_mpc};
            m_all  = {m_lqg,  m_lqi,  m_fpd,  m_mpc};
        else
            sd_all = {sd_lqg, sd_lqi, sd_fpd};
            m_all  = {m_lqg,  m_lqi,  m_fpd};
        end

        noise_tag = 'IDEAL'; if NOISE_ENABLE, noise_tag = 'NOISE ON'; end
        if TASK_ID == 1
            fprintf('\n=========================================================================================================\n');
            fprintf('TASK 1 STEP HOVER SUMMARY — Target [%.2g, %.2g, %.2g, %.2g] (%s, Settling Time ts +/-2%% & Accuracy)\n', ...
                SETPOINT_TARGET, noise_tag);
            fprintf('=========================================================================================================\n');
            fprintf('%-15s | %7s | %7s | %7s | %7s | %8s | %8s | %8s | %9s\n', ...
                'Controller', 'ts_X(s)', 'ts_Y(s)', 'ts_Z(s)', 'ts_Psi', 'POT_Psi%', 'ess_X(m)', 'ess_Y(m)', 'RMSE_3D');
            fprintf('---------------------------------------------------------------------------------------------------------\n');
            for i = 1:numel(sd_all)
                c = m_all{i}.channels;
                fprintf('%-15s | %7.2f | %7.2f | %7.2f | %7.2f | %8.2f | %8.4f | %8.4f | %9.4f\n', ...
                    sd_all{i}.controller, c(1).settling_time_s, c(2).settling_time_s, ...
                    c(3).settling_time_s, c(4).settling_time_s, c(4).overshoot_pct, ...
                    c(1).steady_state_err, c(2).steady_state_err, m_all{i}.rmse_3d);
            end
            fprintf('=========================================================================================================\n');
        else
            fprintf('\n=====================================================================================\n');
            fprintf('MISSION COMPLETION SUMMARY — TASK %d (%s, %s, Round-Trip to Origin)\n', ...
                TASK_ID, upper(task_sc), noise_tag);
            fprintf('=====================================================================================\n');
            fprintf('%-15s | %-6s | %12s | %11s | %10s | %9s | %8s\n', ...
                'Controller', 'Done', 'Time (s)', 'E_elec (J)', 'E (mAh)', 'P_avg (W)', 'P_pk (W)');
            fprintf('-------------------------------------------------------------------------------------\n');
            for i = 1:numel(sd_all)
                s = sd_all{i};
                d_str = 'YES'; if ~s.mission_completed, d_str = 'NO'; end
                fprintf('%-15s | %-6s | %12.2f | %11.1f | %10.2f | %9.1f | %8.1f\n', ...
                    s.controller, d_str, s.t_complete, s.energy.E_elec_J, ...
                    s.energy.E_elec_mAh, s.energy.P_avg_W, s.energy.P_peak_W);
            end
            fprintf('=====================================================================================\n');
        end

        if SHOW_2D_PLOTS
            cmp_opts = task_opts;
            cmp_opts.noise_tag = noise_tag;
            plot_compare_results(sd_all, [], cmp_opts);
            drawnow;
        end
        if SHOW_3D
            if SHOW_2D_PLOTS, drawnow; end
            animate_tricopter_3d(sd_all, [], struct('shared_bounds', true, 'start_delay', ANIM_START_DELAY));
        end

    case 'lqg'
        task_opts.show_3d = SHOW_3D;
        [sd_lqg, m_lqg] = run_lqg_sim(task_sc, SHOW_2D_PLOTS, task_opts);

    case 'lqi'
        task_opts.show_3d = SHOW_3D;
        [sd_lqi, m_lqi] = run_lqi_sim(task_sc, SHOW_2D_PLOTS, task_opts);

    case 'fuzzy'
        fuzzy_opts.show_3d = SHOW_3D;
        [sd_fpd, m_fpd] = run_fuzzy_sim(task_sc, SHOW_2D_PLOTS, fuzzy_opts);

    case 'mpc'
        task_opts.show_3d = SHOW_3D;
        [sd_mpc, m_mpc] = run_mpc_sim(task_sc, SHOW_2D_PLOTS, task_opts);

    case 'benchmark'
        results = compare_controllers(true);

    case 'thesis_export'
        summary = export_thesis_figures(SHOW_IN_EXPORT);

    otherwise
        error('Invalid RUN_MODE: %s', RUN_MODE);
end
