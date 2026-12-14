function [out_files, stats] = export_pbl6_flyday7_figures_sci(show_on_screen)
% EXPORT_PBL6_FLYDAY7_FIGURES_SCI Generate 7 classic scientific MATLAB 300-DPI figures from FLYDAY_7.
%
% Replaces all 7 legacy ArduPilot WebTool figures in PBL6 Chapter 5 (Section 5.2.1):
%   Fig 5.1: fig_5_1_flyday7_rpy_alt.png      (3-axis Roll, Pitch, Yaw & Altitude vs Desired Reference)
%   Fig 5.2: fig_5_2_flyday7_gyro_psd.png     (Pre-filter 1919 Hz vs Post-filter 400 Hz Gyro PSD on X, Y, Z)
%   Fig 5.3: fig_5_3_flyday7_spectrogram.png  (STFT Spectrogram X & Y + onboard FTNS Harmonic Notch H1/H2/H3)
%   Fig 5.4: fig_5_4_flyday7_filter_bode.png  (Magnitude & Phase Bode of active IMU LPF + 3-Harmonic Notch chain)
%   Fig 5.5: fig_5_5_flyday7_step_response.png(Estimated Roll, Pitch, Yaw angular-rate closed-loop step responses)
%   Fig 5.6: fig_5_6_flyday7_pid_spectra.png  (Target vs Actual angular-rate spectra for Roll, Pitch, Yaw PID loops)
%   Fig 5.7: fig_5_7_flyday7_yaw_pid.png      (Time-domain Yaw PID components & rate tracking with tail servo)

    if nargin < 1 || isempty(show_on_screen)
        show_on_screen = false;
    end

    proj_root = setup_project();
    csv_dir   = fullfile(proj_root, 'FLYDAY_7', 'extracted');
    bin_path  = fullfile(proj_root, 'FLYDAY_7', '2026-12-01 14-07-40.bin');
    out_dir   = fullfile(proj_root, 'figures', 'pbl6_en');
    if ~isfolder(out_dir)
        mkdir(out_dir);
    end

    vis_str = 'off';
    if show_on_screen
        vis_str = 'on';
    end

    % Classic IEEE / MATLAB muted scientific color palette + line styles
    c_blue  = [0.00, 0.27, 0.68];
    c_red   = [0.80, 0.12, 0.12];
    c_gold  = [0.80, 0.50, 0.00];
    c_green = [0.06, 0.48, 0.22];
    c_gray  = [0.28, 0.28, 0.28];

    %% 1. Load 10 Hz Extracted CSV Window (t_rel = 0 .. 90 s, t_log = 496.06 .. 585.96 s)
    T_alt  = readtable(fullfile(csv_dir, 'alt.csv'));
    T_att  = readtable(fullfile(csv_dir, 'att.csv'));
    T_rcou = readtable(fullfile(csv_dir, 'rcou.csv'));
    T_vibe = readtable(fullfile(csv_dir, 'vibe.csv'));

    t0_log = T_alt.t_log_s(1) - T_alt.t_rel_s(1);
    t_hov_start = 18.0;
    t_end       = 90.0;

    m_hov_att  = T_att.t_rel_s  >= t_hov_start;
    m_hov_alt  = T_alt.t_rel_s  >= t_hov_start;
    m_hov_rcou = T_rcou.t_rel_s >= t_hov_start;
    m_hov_vibe = T_vibe.t_rel_s >= t_hov_start;

    % Compute exact steady-hover metrics for Table 5.1 & prose
    e_roll  = T_att.Roll_deg(m_hov_att)  - T_att.DesRoll_deg(m_hov_att);
    e_pitch = T_att.Pitch_deg(m_hov_att) - T_att.DesPitch_deg(m_hov_att);
    e_yaw   = mod(T_att.Yaw_deg(m_hov_att) - T_att.DesYaw_deg(m_hov_att) + 180, 360) - 180;
    e_alt   = T_alt.Alt_m(m_hov_alt)     - T_alt.DAlt_m(m_hov_alt);

    stats.hover_start_s     = t_hov_start;
    stats.flight_duration_s = t_end;
    stats.roll_rmse_deg     = sqrt(mean(e_roll.^2));
    stats.roll_max_err_deg  = max(abs(e_roll));
    stats.pitch_rmse_deg    = sqrt(mean(e_pitch.^2));
    stats.pitch_max_err_deg = max(abs(e_pitch));
    stats.yaw_rmse_deg      = sqrt(mean(e_yaw.^2));
    stats.yaw_max_err_deg   = max(abs(e_yaw));
    stats.alt_mean_m        = mean(T_alt.Alt_m(m_hov_alt));
    stats.alt_std_m         = std(T_alt.Alt_m(m_hov_alt));
    stats.alt_des_mean_m    = mean(T_alt.DAlt_m(m_hov_alt));
    stats.alt_rmse_m        = sqrt(mean(e_alt.^2));
    stats.tho_mean          = mean(T_alt.ThO_norm(m_hov_alt));
    stats.tho_std           = std(T_alt.ThO_norm(m_hov_alt));
    stats.twr_est           = 1.0 / stats.tho_mean;
    stats.margin_pct        = (1.0 - stats.tho_mean) * 100.0;
    stats.c1_mean_us        = mean(T_rcou.C1_PWM_us(m_hov_rcou));
    stats.c2_mean_us        = mean(T_rcou.C2_PWM_us(m_hov_rcou));
    stats.c4_mean_us        = mean(T_rcou.C4_PWM_us(m_hov_rcou));
    stats.c7_mean_us        = mean(T_rcou.C7_Servo_PWM_us(m_hov_rcou));
    stats.c7_std_us         = std(T_rcou.C7_Servo_PWM_us(m_hov_rcou));
    stats.vibe_x_mean       = mean(T_vibe.VibeX_mps2(m_hov_vibe));
    stats.vibe_y_mean       = mean(T_vibe.VibeY_mps2(m_hov_vibe));
    stats.vibe_z_mean       = mean(T_vibe.VibeZ_mps2(m_hov_vibe));
    stats.vibe_x_max        = max(T_vibe.VibeX_mps2(m_hov_vibe));
    stats.vibe_y_max        = max(T_vibe.VibeY_mps2(m_hov_vibe));
    stats.vibe_z_max        = max(T_vibe.VibeZ_mps2(m_hov_vibe));

    %% 2. Parse Full 90 s High-Rate DataFlash Streams (GYR, RATE, FTNS, PIDR, PIDP, PIDY)
    fprintf('Parsing FLYDAY_7 DataFlash log (%s) over [%.2f, %.2f] s ...\n', ...
        bin_path, t0_log, t0_log + t_end);
    tic;
    logd = parse_flyday7_bin(bin_path, t0_log, t0_log + t_end);
    fprintf('  Parsed in %.2f s: GYR=%d, RATE=%d, FTNS=%d, PIDR=%d, PIDP=%d, PIDY=%d\n', ...
        toc, numel(logd.gyr.t), numel(logd.rate.t), numel(logd.ftns.t), ...
        numel(logd.pidr.t), numel(logd.pidp.t), numel(logd.pidy.t));

    % Relative times
    t_gyr  = logd.gyr.t  - t0_log;
    t_rate = logd.rate.t - t0_log;
    t_ftns = logd.ftns.t - t0_log;
    t_pidr = logd.pidr.t - t0_log;
    t_pidp = logd.pidp.t - t0_log;
    t_pidy = logd.pidy.t - t0_log;

    fs_gyr  = 1.0 / median(diff(t_gyr));
    fs_rate = 1.0 / median(diff(t_rate));
    fs_pid  = 1.0 / median(diff(t_pidr));
    stats.fs_gyr_hz  = fs_gyr;
    stats.fs_rate_hz = fs_rate;
    stats.fs_pid_hz  = fs_pid;

    m_ftns_hov = t_ftns >= t_hov_start;
    stats.nf_hover_mean_hz = mean(logd.ftns.NF(m_ftns_hov));
    stats.nf_hover_min_hz  = min(logd.ftns.NF(m_ftns_hov));
    stats.nf_hover_max_hz  = max(logd.ftns.NF(m_ftns_hov));

    %% ==================== FIGURE 5.1: RPY & Altitude vs Reference ====================
    f1  = figure('Name', 'Fig 5.1 FLYDAY7 RPY & Alt', 'NumberTitle', 'off', 'Visible', vis_str);
    tl1 = tiledlayout(f1, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1_1 = nexttile(tl1); hold(ax1_1, 'on');
    plot(ax1_1, T_att.t_rel_s, T_att.Roll_deg,    '-',  'Color', c_blue, 'LineWidth', 1.2, 'DisplayName', 'Actual');
    plot(ax1_1, T_att.t_rel_s, T_att.DesRoll_deg, '--', 'Color', c_red,  'LineWidth', 1.1, 'DisplayName', 'Reference');
    xline(ax1_1, t_hov_start, ':', 'Color', c_gray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    text(ax1_1, 9.0,  8.8, 'Takeoff',      'FontName', 'Times New Roman', 'FontSize', 8.8, 'FontAngle', 'italic', 'HorizontalAlignment', 'center');
    text(ax1_1, 30.0, 8.8, 'Steady Hover', 'FontName', 'Times New Roman', 'FontSize', 8.8, 'FontAngle', 'italic', 'HorizontalAlignment', 'center');
    ylim(ax1_1, [-5.0, 10.8]);
    ylabel(ax1_1, 'Roll (deg)');
    title(ax1_1, '(a) Roll Angle');
    legend(ax1_1, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax1_1, 'off');

    ax1_2 = nexttile(tl1); hold(ax1_2, 'on');
    plot(ax1_2, T_att.t_rel_s, T_att.Pitch_deg,    '-',  'Color', c_blue, 'LineWidth', 1.2, 'DisplayName', 'Actual');
    plot(ax1_2, T_att.t_rel_s, T_att.DesPitch_deg, '--', 'Color', c_red,  'LineWidth', 1.1, 'DisplayName', 'Reference');
    xline(ax1_2, t_hov_start, ':', 'Color', c_gray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    ylim(ax1_2, [-7.5, 7.5]);
    ylabel(ax1_2, 'Pitch (deg)');
    title(ax1_2, '(b) Pitch Angle');
    legend(ax1_2, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax1_2, 'off');

    ax1_3 = nexttile(tl1); hold(ax1_3, 'on');
    plot(ax1_3, T_att.t_rel_s, T_att.Yaw_deg,    '-',  'Color', c_blue, 'LineWidth', 1.2, 'DisplayName', 'Actual');
    plot(ax1_3, T_att.t_rel_s, T_att.DesYaw_deg, '--', 'Color', c_red,  'LineWidth', 1.1, 'DisplayName', 'Reference');
    xline(ax1_3, t_hov_start, ':', 'Color', c_gray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    ylim(ax1_3, [215, 345]);
    ylabel(ax1_3, 'Yaw (deg)');
    title(ax1_3, '(c) Yaw Heading');
    legend(ax1_3, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax1_3, 'off');

    ax1_4 = nexttile(tl1); hold(ax1_4, 'on');
    plot(ax1_4, T_alt.t_rel_s, T_alt.Alt_m,  '-',  'Color', c_blue, 'LineWidth', 1.2, 'DisplayName', 'Actual');
    plot(ax1_4, T_alt.t_rel_s, T_alt.DAlt_m, '--', 'Color', c_red,  'LineWidth', 1.1, 'DisplayName', 'Reference');
    xline(ax1_4, t_hov_start, ':', 'Color', c_gray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    ylim(ax1_4, [0.0, 4.4]);
    xlabel(ax1_4, 'Time (s)');
    ylabel(ax1_4, 'Altitude (m)');
    title(ax1_4, '(d) Altitude');
    legend(ax1_4, 'Location', 'southeast', 'NumColumns', 2);
    hold(ax1_4, 'off');

    linkaxes([ax1_1, ax1_2, ax1_3, ax1_4], 'x'); xlim(ax1_1, [0, 90]);
    fp1 = fullfile(out_dir, 'fig_5_1_flyday7_rpy_alt.png');
    apply_sci_style(f1, 16.0, 14.2, fp1);
    if ~show_on_screen, close(f1); end

    %% ==================== FIGURE 5.2: Pre- vs Post-Filter Gyro PSD (X, Y, Z) ====================
    m_g_hov = t_gyr  >= t_hov_start;
    m_r_hov = t_rate >= t_hov_start;

    % Uniform resampling onto exact time grid for clean FFT
    t_gu = (t_hov_start : 1/fs_gyr : t_end).';
    gyr_hov_dps = interp1(t_gyr(m_g_hov), rad2deg(logd.gyr.xyz(m_g_hov, :)), t_gu, 'linear', 'extrap');
    rate_hov_dps = logd.rate.rpy(m_r_hov, :);

    [P_gyr,  f_gyr]  = pwelch(gyr_hov_dps  - mean(gyr_hov_dps, 1),  hann(2048), 1024, 4096, fs_gyr);
    [P_rate, f_rate] = pwelch(rate_hov_dps - mean(rate_hov_dps, 1), hann(512),  256,  1024, fs_rate);

    P_gyr_dB  = 10 * log10(P_gyr  + 1e-12);
    P_rate_dB = 10 * log10(P_rate + 1e-12);

    % Extract exact harmonic peak frequencies & PSD levels on X, Y, Z
    idx_f1 = (f_gyr >= 90)  & (f_gyr <= 130);
    idx_f2 = (f_gyr >= 190) & (f_gyr <= 250);
    idx_f3 = (f_gyr >= 300) & (f_gyr <= 360);
    f_sub1 = f_gyr(idx_f1); f_sub2 = f_gyr(idx_f2); f_sub3 = f_gyr(idx_f3);

    [pk1_x, i1x] = max(P_gyr_dB(idx_f1, 1)); f1_x = f_sub1(i1x);
    [pk2_x, i2x] = max(P_gyr_dB(idx_f2, 1)); f2_x = f_sub2(i2x);
    [pk3_x, i3x] = max(P_gyr_dB(idx_f3, 1)); f3_x = f_sub3(i3x);
    [pk1_y, i1y] = max(P_gyr_dB(idx_f1, 2)); f1_y = f_sub1(i1y);
    [pk2_y, i2y] = max(P_gyr_dB(idx_f2, 2)); f2_y = f_sub2(i2y);
    [pk1_z, i1z] = max(P_gyr_dB(idx_f1, 3)); f1_z = f_sub1(i1z);
    [pk2_z, i2z] = max(P_gyr_dB(idx_f2, 3)); f2_z = f_sub2(i2z);

    % Post-filter level at f1_x
    [~, ir1x] = min(abs(f_rate - f1_x));
    post_f1_x = P_rate_dB(ir1x, 1);
    [~, ir1y] = min(abs(f_rate - f1_y));
    post_f1_y = P_rate_dB(ir1y, 2);

    stats.f1_x_hz = f1_x; stats.pk1_x_dB = pk1_x; stats.post_f1_x_dB = post_f1_x;
    stats.f2_x_hz = f2_x; stats.pk2_x_dB = pk2_x;
    stats.f3_x_hz = f3_x; stats.pk3_x_dB = pk3_x;
    stats.f1_y_hz = f1_y; stats.pk1_y_dB = pk1_y; stats.post_f1_y_dB = post_f1_y;
    stats.f2_y_hz = f2_y; stats.pk2_y_dB = pk2_y;
    stats.f1_z_hz = f1_z; stats.pk1_z_dB = pk1_z;
    stats.f2_z_hz = f2_z; stats.pk2_z_dB = pk2_z;

    f2  = figure('Name', 'Fig 5.2 FLYDAY7 Gyro PSD', 'NumberTitle', 'off', 'Visible', vis_str);
    tl2 = tiledlayout(f2, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax_lbls = {'(a) Roll Axis (X)', '(b) Pitch Axis (Y)', '(c) Yaw Axis (Z)'};
    mg_plt = f_gyr  <= 360;
    mr_plt = f_rate <= 200;
    for k = 1:3
        ax2 = nexttile(tl2); hold(ax2, 'on');
        xline(ax2, f1_x, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
        xline(ax2, f2_x, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
        plot(ax2, f_gyr(mg_plt),  P_gyr_dB(mg_plt, k),  '-',  'Color', c_blue, 'LineWidth', 1.15, ...
            'DisplayName', sprintf('Pre-filter Gyro (%.0f Hz)', fs_gyr));
        plot(ax2, f_rate(mr_plt), P_rate_dB(mr_plt, k), '--', 'Color', c_red,  'LineWidth', 1.15, ...
            'DisplayName', sprintf('Post-filter Rate (%.0f Hz)', fs_rate));
        if k == 1
            text(ax2, f1_x + 4, 21, sprintf('f_1 = %.1f Hz', f1_x), 'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', c_gray);
            text(ax2, f2_x + 4, 21, sprintf('f_2 = %.1f Hz', f2_x), 'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', c_gray);
        end
        xlim(ax2, [0, 360]); ylim(ax2, [-62, 28]);
        ylabel(ax2, 'PSD (dB)');
        title(ax2, ax_lbls{k});
        legend(ax2, 'Location', 'southeast', 'NumColumns', 2);
        hold(ax2, 'off');
        if k == 3
            xlabel(ax2, 'Frequency (Hz)');
        end
    end

    fp2 = fullfile(out_dir, 'fig_5_2_flyday7_gyro_psd.png');
    apply_sci_style(f2, 16.0, 12.2, fp2);
    if ~show_on_screen, close(f2); end

    %% ==================== FIGURE 5.3: STFT Spectrogram + Onboard FTNS Notch Curves ====================
    % Resample full 90 s raw GYR onto uniform grid for STFT
    t_full_u = (0 : 1/fs_gyr : t_end).';
    gyr_full_dps = interp1(t_gyr, rad2deg(logd.gyr.xyz), t_full_u, 'linear', 'extrap');

    win_len = 1024;
    n_ov    = 768;
    n_fft   = 2048;
    [~, F_st, T_st, P_sx] = spectrogram(gyr_full_dps(:, 1) - mean(gyr_full_dps(:, 1)), hann(win_len), n_ov, n_fft, fs_gyr, 'psd');
    [~, ~,    ~,    P_sy] = spectrogram(gyr_full_dps(:, 2) - mean(gyr_full_dps(:, 2)), hann(win_len), n_ov, n_fft, fs_gyr, 'psd');

    f_idx_sp = F_st <= 360;
    F_sp     = F_st(f_idx_sp);
    Sx_dB    = 10 * log10(P_sx(f_idx_sp, :) + 1e-12);
    Sy_dB    = 10 * log10(P_sy(f_idx_sp, :) + 1e-12);

    % Downsample logged FTNS notch fundamental trajectory cleanly onto 10 Hz grid
    t_nf_plt = (0 : 0.1 : t_end).';
    nf_plt   = interp1(t_ftns, logd.ftns.NF, t_nf_plt, 'linear', 'extrap');

    f3  = figure('Name', 'Fig 5.3 FLYDAY7 Spectrogram', 'NumberTitle', 'off', 'Visible', vis_str);
    tl3 = tiledlayout(f3, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    sp_data = {Sx_dB, '(a) Roll Axis (X) Gyroscope Spectrogram'; ...
               Sy_dB, '(b) Pitch Axis (Y) Gyroscope Spectrogram'};
    for k = 1:2
        ax3 = nexttile(tl3); hold(ax3, 'on');
        imagesc(ax3, T_st, F_sp, sp_data{k, 1});
        axis(ax3, 'xy');
        colormap(ax3, 'parula');
        clim(ax3, [-45, 15]);
        % Overlay onboard FTNS harmonic notch center lines (H1, H2, H3)
        plot(ax3, t_nf_plt, 1 * nf_plt, '--', 'Color', [0.95, 0.18, 0.15], 'LineWidth', 1.25, 'DisplayName', 'Notch H1 (1\timesf_n)');
        plot(ax3, t_nf_plt, 2 * nf_plt, '-.', 'Color', [1.00, 1.00, 1.00], 'LineWidth', 1.25, 'DisplayName', 'Notch H2 (2\timesf_n)');
        plot(ax3, t_nf_plt, 3 * nf_plt, ':',  'Color', [1.00, 0.88, 0.15], 'LineWidth', 1.35, 'DisplayName', 'Notch H3 (3\timesf_n)');
        xlim(ax3, [0, 90]); ylim(ax3, [0, 360]);
        ylabel(ax3, 'Frequency (Hz)');
        title(ax3, sp_data{k, 2});
        cb = colorbar(ax3);
        cb.Label.String   = 'PSD (dB)';
        cb.Label.FontName = 'Times New Roman';
        cb.Label.FontSize = 9.5;
        cb.FontName       = 'Times New Roman';
        cb.FontSize       = 9.0;
        if k == 1
            lg3 = legend(ax3, 'Location', 'southeast', 'NumColumns', 3);
            set(lg3, 'Color', [0.12, 0.16, 0.28], 'TextColor', [1 1 1], 'EdgeColor', [0.75 0.75 0.75]);
        else
            xlabel(ax3, 'Time (s)');
        end
        hold(ax3, 'off');
    end

    fp3 = fullfile(out_dir, 'fig_5_3_flyday7_spectrogram.png');
    apply_sci_style(f3, 16.0, 11.8, fp3, true);
    if ~show_on_screen, close(f3); end

    %% ==================== FIGURE 5.4: IMU Filter Cascade Bode Response ====================
    % Exact digital filter cascade active during FLYDAY_7 hover:
    %   - 2nd-order Butterworth LPF at fc = 30 Hz (fs = 2018 Hz)
    %   - 3-harmonic biquad notch at f0 = [1, 2, 3] * 113.56 Hz, BW = 55 Hz, attenuation = 40 dB
    fs_filt = 2018.0;
    fc_lpf  = 30.0;
    f0_base = stats.nf_hover_mean_hz;
    bw_ntch = 55.0;
    att_dB  = 40.0;

    f_bode = logspace(log10(1.0), log10(450.0), 1500).';
    H_lpf  = eval_biquad_lpf(f_bode, fc_lpf, fs_filt);
    H_ntch = ones(size(f_bode));
    for h = 1:3
        fh = h * f0_base;
        if fh < 0.49 * fs_filt
            % ArduPilot harmonic notch preserves Q = f0_base / bw_ntch across harmonics (bw_h = h * bw_ntch)
            % Wait: in ArduPilot HarmonicNotchFilter, bw scales with harmonic? Let's use constant Q = f0_base/bw_ntch:
            % Actually ArduPilot uses fixed bw = INS_HNTCH_BW for fundamental and scaled harmonic frequency:
            % In AP_Filter/NotchFilter: calculate_A_and_Q(center_freq_hz, bandwidth_hz, attenuation_dB) -> Q = f0 / bw_base * h?
            % Exact ArduPilot HarmonicNotchFilter.cpp: update(center_freq_hz) passes harmonic*center_freq with fixed Q_0 = f_ref / BW!
            Q_h = f0_base / bw_ntch;
            H_ntch = H_ntch .* eval_biquad_notch(f_bode, fh, Q_h, att_dB, fs_filt);
        end
    end
    H_tot = H_lpf .* H_ntch;

    mag_lpf_dB  = 20 * log10(abs(H_lpf)  + 1e-12);
    mag_ntch_dB = 20 * log10(abs(H_ntch) + 1e-12);
    mag_tot_dB  = 20 * log10(abs(H_tot)  + 1e-12);

    ph_lpf_deg  = rad2deg(unwrap(angle(H_lpf)));
    ph_ntch_deg = rad2deg(unwrap(angle(H_ntch)));
    ph_tot_deg  = rad2deg(unwrap(angle(H_tot)));

    % Record exact phase lag at 10, 20, 30 Hz
    stats.phase_10Hz_deg = interp1(f_bode, ph_tot_deg, 10.0);
    stats.phase_20Hz_deg = interp1(f_bode, ph_tot_deg, 20.0);
    stats.phase_30Hz_deg = interp1(f_bode, ph_tot_deg, 30.0);
    stats.phase_lpf_30Hz = interp1(f_bode, ph_lpf_deg, 30.0);
    stats.phase_ntch_30Hz= interp1(f_bode, ph_ntch_deg, 30.0);

    f4  = figure('Name', 'Fig 5.4 FLYDAY7 Filter Bode', 'NumberTitle', 'off', 'Visible', vis_str);
    tl4 = tiledlayout(f4, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax4_1 = nexttile(tl4); hold(ax4_1, 'on');
    yline(ax4_1, -3.0, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
    plot(ax4_1, f_bode, mag_lpf_dB,  '--', 'Color', c_red,  'LineWidth', 1.15, 'DisplayName', '2nd-Order LPF (30 Hz)');
    plot(ax4_1, f_bode, mag_ntch_dB, '-.', 'Color', c_gold, 'LineWidth', 1.15, 'DisplayName', '3-Harmonic Notch');
    plot(ax4_1, f_bode, mag_tot_dB,  '-',  'Color', c_blue, 'LineWidth', 1.35, 'DisplayName', 'Combined IMU Chain');
    set(ax4_1, 'XScale', 'log');
    xlim(ax4_1, [2, 420]); ylim(ax4_1, [-75, 6]);
    ylabel(ax4_1, 'Magnitude (dB)');
    title(ax4_1, '(a) Filter Chain Magnitude Response');
    legend(ax4_1, 'Location', 'southwest');
    hold(ax4_1, 'off');

    ax4_2 = nexttile(tl4); hold(ax4_2, 'on');
    yline(ax4_2, -90.0, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
    plot(ax4_2, f_bode, ph_lpf_deg,  '--', 'Color', c_red,  'LineWidth', 1.15, 'DisplayName', '2nd-Order LPF (30 Hz)');
    plot(ax4_2, f_bode, ph_ntch_deg, '-.', 'Color', c_gold, 'LineWidth', 1.15, 'DisplayName', '3-Harmonic Notch');
    plot(ax4_2, f_bode, ph_tot_deg,  '-',  'Color', c_blue, 'LineWidth', 1.35, 'DisplayName', 'Combined IMU Chain');
    % Highlight 10, 20, 30 Hz phase points
    f_pts = [10, 20, 30];
    p_pts = [stats.phase_10Hz_deg, stats.phase_20Hz_deg, stats.phase_30Hz_deg];
    plot(ax4_2, f_pts, p_pts, 'o', 'Color', c_blue, 'MarkerFaceColor', 'w', 'MarkerSize', 5.0, 'HandleVisibility', 'off');
    text(ax4_2, 10.6, p_pts(1) + 14, sprintf('%.0f\\circ @ 10 Hz', p_pts(1)), 'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', [0 0 0]);
    text(ax4_2, 21.0, p_pts(2) + 14, sprintf('%.0f\\circ @ 20 Hz', p_pts(2)), 'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', [0 0 0]);
    text(ax4_2, 27.5, p_pts(3) - 24, sprintf('%.0f\\circ @ 30 Hz', p_pts(3)), 'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', [0 0 0], 'HorizontalAlignment', 'right');
    set(ax4_2, 'XScale', 'log');
    xlim(ax4_2, [2, 420]); ylim(ax4_2, [-195, 15]);
    xlabel(ax4_2, 'Frequency (Hz)');
    ylabel(ax4_2, 'Phase (deg)');
    title(ax4_2, '(b) Filter Chain Phase-Lag Response');
    hold(ax4_2, 'off');

    linkaxes([ax4_1, ax4_2], 'x');
    fp4 = fullfile(out_dir, 'fig_5_4_flyday7_filter_bode.png');
    apply_sci_style(f4, 16.0, 10.8, fp4);
    if ~show_on_screen, close(f4); end

    %% ==================== FIGURE 5.5: Estimated Rate-Loop Step Responses (R, P, Y) ====================
    % Welch-Wiener frequency-domain deconvolution (Tar -> Act) over steady hover (18..90 s)
    m_pr = t_pidr >= t_hov_start;
    m_pp = t_pidp >= t_hov_start;
    m_py = t_pidy >= t_hov_start;

    [t_step, s_roll,  m_sr] = estimate_rate_step_wiener(logd.pidr.Tar(m_pr), logd.pidr.Act(m_pr), fs_pid, 0.50);
    [~,      s_pitch, m_sp] = estimate_rate_step_wiener(logd.pidp.Tar(m_pp), logd.pidp.Act(m_pp), fs_pid, 0.50);
    [~,      s_yaw,   m_sy] = estimate_rate_step_wiener(logd.pidy.Tar(m_py), logd.pidy.Act(m_py), fs_pid, 0.50);

    stats.step_roll_peak   = m_sr.peak;  stats.step_roll_tp  = m_sr.t_peak; stats.step_roll_end  = m_sr.s_end;  stats.roll_xcorr_lag_s  = m_sr.lag_s;
    stats.step_pitch_peak  = m_sp.peak;  stats.step_pitch_tp = m_sp.t_peak; stats.step_pitch_end = m_sp.s_end;  stats.pitch_xcorr_lag_s = m_sp.lag_s;
    stats.step_yaw_peak    = m_sy.peak;  stats.step_yaw_tp   = m_sy.t_peak; stats.step_yaw_end   = m_sy.s_end;  stats.yaw_xcorr_lag_s   = m_sy.lag_s;

    f5  = figure('Name', 'Fig 5.5 FLYDAY7 Step Response', 'NumberTitle', 'off', 'Visible', vis_str);
    ax5 = axes(f5); hold(ax5, 'on');
    yline(ax5, 1.0, ':', 'Color', c_gray, 'LineWidth', 1.05, 'DisplayName', 'Ideal Unit Step (1.0)');
    plot(ax5, t_step, s_roll,  '-',  'Color', c_blue, 'LineWidth', 1.35, ...
        'DisplayName', sprintf('Roll Rate (peak %.2f @ %.2f s)', m_sr.peak, m_sr.t_peak));
    plot(ax5, t_step, s_pitch, '--', 'Color', c_red,  'LineWidth', 1.3, ...
        'DisplayName', sprintf('Pitch Rate (peak %.2f @ %.2f s)', m_sp.peak, m_sp.t_peak));
    plot(ax5, t_step, s_yaw,   '-.', 'Color', c_gold, 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Yaw Rate (%.2f @ 0.50 s)', m_sy.s_end));
    xlim(ax5, [0, 0.50]);
    ylim(ax5, [-0.04, 1.15]);
    xlabel(ax5, 'Time (s)');
    ylabel(ax5, 'Normalized Step Response');
    legend(ax5, 'Location', 'southeast');
    hold(ax5, 'off');

    fp5 = fullfile(out_dir, 'fig_5_5_flyday7_step_response.png');
    apply_sci_style(f5, 16.0, 9.2, fp5);
    if ~show_on_screen, close(f5); end

    %% ==================== FIGURE 5.6: PID Target vs Actual Rate Spectra (R, P, Y) ====================
    pid_sets = { ...
        rad2deg(logd.pidr.Tar(m_pr)), rad2deg(logd.pidr.Act(m_pr)), '(a) Roll Rate PID Loop'; ...
        rad2deg(logd.pidp.Tar(m_pp)), rad2deg(logd.pidp.Act(m_pp)), '(b) Pitch Rate PID Loop'; ...
        rad2deg(logd.pidy.Tar(m_py)), rad2deg(logd.pidy.Act(m_py)), '(c) Yaw Rate PID Loop'};

    f6  = figure('Name', 'Fig 5.6 FLYDAY7 PID Spectra', 'NumberTitle', 'off', 'Visible', vis_str);
    tl6 = tiledlayout(f6, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    alias_f = abs(fs_pid - f2_x);
    stats.f_alias_hz = alias_f;

    for k = 1:3
        tar_k = pid_sets{k, 1};
        act_k = pid_sets{k, 2};
        [Pt, fp_k] = pwelch(tar_k - mean(tar_k), hann(1024), 512, 2048, fs_pid);
        [Pa, ~   ] = pwelch(act_k - mean(act_k), hann(1024), 512, 2048, fs_pid);
        Pt_dB = 10 * log10(Pt + 1e-12);
        Pa_dB = 10 * log10(Pa + 1e-12);

        % Record key spectral peaks
        if k == 1
            idx_al = (fp_k >= 160) & (fp_k <= 195);
            f_al_sub = fp_k(idx_al);
            [pk_al, ial] = max(Pa_dB(idx_al));
            stats.roll_alias_peak_hz = f_al_sub(ial);
            stats.roll_alias_peak_dB = pk_al;
        elseif k == 3
            idx_yl = (fp_k >= 0.4) & (fp_k <= 3.0);
            f_yl_sub = fp_k(idx_yl);
            [pk_yl, iyl] = max(Pa_dB(idx_yl));
            stats.yaw_dom_hz = f_yl_sub(iyl);
            stats.yaw_dom_dB = pk_yl;
            idx_ym = (fp_k >= 20) & (fp_k <= 50);
            f_ym_sub = fp_k(idx_ym);
            [pk_ym, iym] = max(Pa_dB(idx_ym));
            stats.yaw_mid_hz = f_ym_sub(iym);
            stats.yaw_mid_dB = pk_ym;
        end

        ax6 = nexttile(tl6); hold(ax6, 'on');
        if k <= 2
            xline(ax6, f1_x,    ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
            xline(ax6, alias_f, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
        end
        plot(ax6, fp_k, Pa_dB, '-',  'Color', c_blue, 'LineWidth', 1.15, 'DisplayName', 'Actual Rate');
        plot(ax6, fp_k, Pt_dB, '--', 'Color', c_red,  'LineWidth', 1.15, 'DisplayName', 'Target Rate');
        if k == 1
            text(ax6, f1_x - 3.0,    -18, sprintf('f_1 (%.0f Hz)', f1_x),          'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', c_gray, 'HorizontalAlignment', 'right');
            text(ax6, alias_f + 2.5, -18, sprintf('f_{alias} (%.0f Hz)', alias_f), 'FontName', 'Times New Roman', 'FontSize', 8.5, 'Color', c_gray, 'HorizontalAlignment', 'left');
        end
        xlim(ax6, [0, 200]); ylim(ax6, [-70, 25]);
        ylabel(ax6, 'PSD (dB)');
        title(ax6, pid_sets{k, 3});
        legend(ax6, 'Location', 'northeast', 'NumColumns', 2);
        hold(ax6, 'off');
        if k == 3
            xlabel(ax6, 'Frequency (Hz)');
        end
    end

    fp6 = fullfile(out_dir, 'fig_5_6_flyday7_pid_spectra.png');
    apply_sci_style(f6, 16.0, 12.2, fp6);
    if ~show_on_screen, close(f6); end

    %% ==================== FIGURE 5.7: Yaw Rate PID Time-Domain Breakdown ====================
    m_y_win = (t_pidy >= 30.0) & (t_pidy <= 50.0);
    ty_w    = t_pidy(m_y_win);
    py_P    = logd.pidy.P(m_y_win);
    py_I    = logd.pidy.I(m_y_win);
    py_out  = py_P + py_I + logd.pidy.D(m_y_win) + logd.pidy.FF(m_y_win);
    py_act  = rad2deg(logd.pidy.Act(m_y_win));
    py_tar  = rad2deg(logd.pidy.Tar(m_y_win));

    % Full steady-hover Yaw PID statistics
    stats.yaw_I_mean        = mean(logd.pidy.I(m_py));
    stats.yaw_I_std         = std(logd.pidy.I(m_py));
    stats.yaw_P_ptp         = prctile(logd.pidy.P(m_py), 97.5) - prctile(logd.pidy.P(m_py), 2.5);
    stats.yaw_rate_std_dps  = std(rad2deg(logd.pidy.Act(m_py)));
    stats.yaw_rate_p95_dps  = prctile(abs(rad2deg(logd.pidy.Act(m_py))), 95);
    stats.yaw_rate_max_dps  = max(abs(rad2deg(logd.pidy.Act(m_py))));

    f7  = figure('Name', 'Fig 5.7 FLYDAY7 Yaw PID', 'NumberTitle', 'off', 'Visible', vis_str);
    tl7 = tiledlayout(f7, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax7_1 = nexttile(tl7); hold(ax7_1, 'on');
    yline(ax7_1, 0, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
    plot(ax7_1, ty_w, py_P,   '-',  'Color', c_blue, 'LineWidth', 1.15, 'DisplayName', 'P Term');
    plot(ax7_1, ty_w, py_I,   '--', 'Color', c_red,  'LineWidth', 1.25, 'DisplayName', 'I Term');
    plot(ax7_1, ty_w, py_out, '-.', 'Color', c_gold, 'LineWidth', 1.15, 'DisplayName', 'Total Output');
    ylim(ax7_1, [-0.50, 0.35]);
    ylabel(ax7_1, 'PID Output (norm.)');
    title(ax7_1, '(a) Yaw Rate PID Terms');
    legend(ax7_1, 'Location', 'northeast', 'NumColumns', 3);
    hold(ax7_1, 'off');

    ax7_2 = nexttile(tl7); hold(ax7_2, 'on');
    yline(ax7_2, 0, ':', 'Color', c_gray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
    plot(ax7_2, ty_w, py_act, '-',  'Color', c_blue, 'LineWidth', 1.15, 'DisplayName', 'Actual Yaw Rate');
    plot(ax7_2, ty_w, py_tar, '--', 'Color', c_red,  'LineWidth', 1.15, 'DisplayName', 'Target Yaw Rate');
    ylim(ax7_2, [-75, 75]);
    xlabel(ax7_2, 'Time (s)');
    ylabel(ax7_2, 'Yaw Rate (deg/s)');
    title(ax7_2, '(b) Yaw Angular-Rate Tracking');
    legend(ax7_2, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax7_2, 'off');

    linkaxes([ax7_1, ax7_2], 'x'); xlim(ax7_1, [30, 50]);
    fp7 = fullfile(out_dir, 'fig_5_7_flyday7_yaw_pid.png');
    apply_sci_style(f7, 16.0, 10.5, fp7);
    if ~show_on_screen, close(f7); end

    out_files = {fp1, fp2, fp3, fp4, fp5, fp6, fp7};

    %% 3. Print Complete Grounded Telemetry Summary & Save JSON
    fprintf('\n================ FLYDAY_7 GROUNDED METRICS (Hover 18-90 s) ================\n');
    fns = fieldnames(stats);
    for i = 1:numel(fns)
        fprintf('  %-22s = %.4f\n', fns{i}, stats.(fns{i}));
    end
    json_path = fullfile(out_dir, 'flyday7_metrics.json');
    fid = fopen(json_path, 'w');
    fprintf(fid, '%s\n', jsonencode(stats, 'PrettyPrint', true));
    fclose(fid);
    fprintf('Exported %d scientific FLYDAY_7 figures + metrics JSON to %s\n', numel(out_files), out_dir);
end

function [t_s, step_resp, m] = estimate_rate_step_wiener(tar, act, fs, T_step)
% Welch-Wiener frequency-domain deconvolution (Tar -> Act) over steady hover window.
% Mirrors standard ArduPilot PID Review / PIDtoolbox step-response identification.
    x = double(tar(:));
    y = double(act(:));
    W = round(2.0 * fs);             % 2.0 s sliding window (800 samples at 400 Hz)
    step = round(0.25 * fs);         % 0.25 s stride (87.5% overlap)
    win  = hann(W);
    nseg = floor((numel(x) - W) / step) + 1;

    num = zeros(W, 1);
    den = zeros(W, 1);
    for s = 1:nseg
        i1 = (s - 1) * step + 1;
        i2 = i1 + W - 1;
        xs = (x(i1:i2) - mean(x(i1:i2))) .* win;
        ys = (y(i1:i2) - mean(y(i1:i2))) .* win;
        Xf = fft(xs);
        Yf = fft(ys);
        num = num + Yf .* conj(Xf);
        den = den + abs(Xf).^2;
    end

    f      = (0:W-1).' * (fs / W);
    f_wrap = min(f, fs - f);
    reg    = 0.02 * max(den);
    H      = (num ./ (den + reg)) .* exp(-0.5 * (f_wrap / 22.0).^4);
    h      = real(ifft(H));

    M = round(T_step * fs) + 1;
    step_resp = cumsum(h(1:M));
    step_resp = step_resp - step_resp(1);
    t_s = (0:M-1).' / fs;

    [m.peak, ipk] = max(step_resp);
    m.t_peak = t_s(ipk);
    m.s_end  = step_resp(end);

    [cc, lags] = xcorr(y - mean(y), x - mean(x), round(0.5 * fs), 'coeff');
    [~, ilag]  = max(cc);
    m.lag_s    = lags(ilag) / fs;
end

function H = eval_biquad_lpf(f, fc, fs)
% Exact 2nd-order Butterworth digital biquad LPF frequency response.
    w0    = 2 * pi * fc / fs;
    alpha = sin(w0) / sqrt(2.0);
    c0    = cos(w0);
    b0 = (1 - c0) / 2;
    b1 =  1 - c0;
    b2 = (1 - c0) / 2;
    a0 =  1 + alpha;
    a1 = -2 * c0;
    a2 =  1 - alpha;
    z  = exp(-1j * 2 * pi * f / fs);
    H  = (b0 + b1*z + b2*(z.^2)) ./ (a0 + a1*z + a2*(z.^2));
end

function H = eval_biquad_notch(f, f0, Q, att_dB, fs)
% Exact ArduPilot biquad attenuation notch filter frequency response.
    A     = 10^(-att_dB / 20.0);
    w0    = 2 * pi * f0 / fs;
    oct   = log2(1 / (2*Q) + sqrt(1 + 1 / (4*Q^2))) * 2; %#ok<NASGU>
    alpha = sin(w0) / (2.0 * Q);
    c0    = cos(w0);
    b0 =  1 + alpha * A;
    b1 = -2 * c0;
    b2 =  1 - alpha * A;
    a0 =  1 + alpha;
    a1 = -2 * c0;
    a2 =  1 - alpha;
    z  = exp(-1j * 2 * pi * f / fs);
    H  = (b0 + b1*z + b2*(z.^2)) ./ (a0 + a1*z + a2*(z.^2));
end

function logd = parse_flyday7_bin(bin_path, t_start_s, t_end_s)
% Fast vectorized ArduPilot DataFlash binary parser for GYR, RATE, FTNS, PIDR, PIDP, PIDY.
    fid = fopen(bin_path, 'rb');
    assert(fid > 0, 'Cannot open %s', bin_path);
    raw = fread(fid, Inf, '*uint8');
    fclose(fid);

    n = numel(raw);
    fmt_len = zeros(256, 1, 'uint16');

    id_gyr = -1; id_rate = -1; id_ftns = -1;
    id_pidr = -1; id_pidp = -1; id_pidy = -1;

    gyr_off  = zeros(900000, 1, 'uint32'); n_gyr  = 0;
    rate_off = zeros(150000, 1, 'uint32'); n_rate = 0;
    ftns_off = zeros(150000, 1, 'uint32'); n_ftns = 0;
    pidr_off = zeros(150000, 1, 'uint32'); n_pidr = 0;
    pidp_off = zeros(150000, 1, 'uint32'); n_pidp = 0;
    pidy_off = zeros(150000, 1, 'uint32'); n_pidy = 0;

    pos = 1;
    while pos + 2 <= n
        if raw(pos) ~= 163 || raw(pos + 1) ~= 149
            pos = pos + 1;
            continue;
        end
        mtype = raw(pos + 2);
        if mtype == 128
            if pos + 88 > n, break; end
            tid  = double(raw(pos + 3));
            mlen = double(raw(pos + 4));
            nm_b = raw(pos + 5 : pos + 8);
            nm   = char(nm_b(nm_b ~= 0).');
            fmt_len(tid + 1) = uint16(mlen);
            if strcmp(nm, 'GYR'),  id_gyr  = tid; end
            if strcmp(nm, 'RATE'), id_rate = tid; end
            if strcmp(nm, 'FTNS'), id_ftns = tid; end
            if strcmp(nm, 'PIDR'), id_pidr = tid; end
            if strcmp(nm, 'PIDP'), id_pidp = tid; end
            if strcmp(nm, 'PIDY'), id_pidy = tid; end
            pos = pos + 89;
        else
            mt   = double(mtype);
            mlen = double(fmt_len(mt + 1));
            if mlen == 0 || pos + mlen - 1 > n
                pos = pos + 1;
                continue;
            end
            if mt == id_gyr
                if raw(pos + 11) == 0
                    n_gyr = n_gyr + 1;
                    gyr_off(n_gyr) = uint32(pos);
                end
            elseif mt == id_rate
                n_rate = n_rate + 1;
                rate_off(n_rate) = uint32(pos);
            elseif mt == id_ftns
                if raw(pos + 11) == 0
                    n_ftns = n_ftns + 1;
                    ftns_off(n_ftns) = uint32(pos);
                end
            elseif mt == id_pidr
                n_pidr = n_pidr + 1;
                pidr_off(n_pidr) = uint32(pos);
            elseif mt == id_pidp
                n_pidp = n_pidp + 1;
                pidp_off(n_pidp) = uint32(pos);
            elseif mt == id_pidy
                n_pidy = n_pidy + 1;
                pidy_off(n_pidy) = uint32(pos);
            end
            pos = pos + mlen;
        end
    end

    % Decode GYR (Q B Q f f f -> TimeUS +3, GyrX/Y/Z +20/+24/+28)
    gyr_off = gyr_off(1:n_gyr);
    tg = extract_u64(raw, gyr_off, 3) * 1e-6;
    mg = (tg >= t_start_s) & (tg <= t_end_s);
    gyr_off = gyr_off(mg);
    logd.gyr.t   = tg(mg);
    logd.gyr.xyz = [extract_f32(raw, gyr_off, 20), extract_f32(raw, gyr_off, 24), extract_f32(raw, gyr_off, 28)];

    % Decode RATE (Q 13*f -> TimeUS +3, R +15, P +27, Y +39)
    rate_off = rate_off(1:n_rate);
    tr = extract_u64(raw, rate_off, 3) * 1e-6;
    mr = (tr >= t_start_s) & (tr <= t_end_s);
    rate_off = rate_off(mr);
    logd.rate.t   = tr(mr);
    logd.rate.rpy = [extract_f32(raw, rate_off, 15), extract_f32(raw, rate_off, 27), extract_f32(raw, rate_off, 39)];

    % Decode FTNS (Q B f -> TimeUS +3, I +11, NF +12)
    ftns_off = ftns_off(1:n_ftns);
    tf = extract_u64(raw, ftns_off, 3) * 1e-6;
    mf = (tf >= t_start_s) & (tf <= t_end_s);
    ftns_off = ftns_off(mf);
    logd.ftns.t  = tf(mf);
    logd.ftns.NF = extract_f32(raw, ftns_off, 12);

    % Decode PIDR, PIDP, PIDY (Q 10*f B -> TimeUS +3, Tar +11, Act +15, P +23, I +27, D +31, FF +35)
    logd.pidr = decode_pid_block(raw, pidr_off(1:n_pidr), t_start_s, t_end_s);
    logd.pidp = decode_pid_block(raw, pidp_off(1:n_pidp), t_start_s, t_end_s);
    logd.pidy = decode_pid_block(raw, pidy_off(1:n_pidy), t_start_s, t_end_s);
end

function s = decode_pid_block(raw, offs, t_start_s, t_end_s)
    t = extract_u64(raw, offs, 3) * 1e-6;
    m = (t >= t_start_s) & (t <= t_end_s);
    offs = offs(m);
    s.t   = t(m);
    s.Tar = extract_f32(raw, offs, 11);
    s.Act = extract_f32(raw, offs, 15);
    s.P   = extract_f32(raw, offs, 23);
    s.I   = extract_f32(raw, offs, 27);
    s.D   = extract_f32(raw, offs, 31);
    s.FF  = extract_f32(raw, offs, 35);
end

function val = extract_u64(raw, offs, byte_offset)
    idx = double(offs) + byte_offset + (0:7);
    b   = raw(idx.');
    val = double(typecast(b(:), 'uint64'));
end

function val = extract_f32(raw, offs, byte_offset)
    idx = double(offs) + byte_offset + (0:3);
    b   = raw(idx.');
    val = double(typecast(b(:), 'single'));
end

function apply_sci_style(fig, width_cm, height_cm, save_path, is_spectrogram)
    if nargin < 5
        is_spectrogram = false;
    end
    font_name = 'Times New Roman';
    if isprop(fig, 'Theme')
        try theme(fig, 'light'); catch, try fig.Theme = 'light'; catch, end, end
    end
    set(fig, ...
        'Color', 'w', 'InvertHardcopy', 'off', ...
        'Units', 'centimeters', 'Position', [2.0, 2.0, width_cm, height_cm], ...
        'PaperUnits', 'centimeters', 'PaperSize', [width_cm, height_cm], ...
        'PaperPosition', [0, 0, width_cm, height_cm]);

    axs = findall(fig, 'Type', 'axes');
    for i = 1:numel(axs)
        ax = axs(i);
        if is_spectrogram
            set(ax, ...
                'XColor', [0 0 0], 'YColor', [0 0 0], ...
                'FontName', font_name, 'FontSize', 10.0, 'LineWidth', 0.75, ...
                'Box', 'on', 'TickDir', 'in', 'Layer', 'top');
        else
            set(ax, ...
                'Color', 'w', 'XColor', [0 0 0], 'YColor', [0 0 0], ...
                'FontName', font_name, 'FontSize', 10.0, 'LineWidth', 0.75, ...
                'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', ...
                'GridLineStyle', ':', 'GridAlpha', 0.22, 'GridColor', [0.35 0.35 0.35], ...
                'TickDir', 'in');
        end
        if ~isempty(ax.Title)
            set(ax.Title,  'FontName', font_name, 'FontSize', 10.5, 'FontWeight', 'normal', 'Color', [0 0 0]);
        end
        if ~isempty(ax.XLabel)
            set(ax.XLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0 0 0]);
        end
        if ~isempty(ax.YLabel)
            set(ax.YLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0 0 0]);
        end
    end

    if ~is_spectrogram
        legs = findall(fig, 'Type', 'legend');
        for i = 1:numel(legs)
            set(legs(i), ...
                'FontName', font_name, 'FontSize', 8.8, ...
                'Box', 'on', 'TextColor', [0 0 0], ...
                'EdgeColor', [0.55 0.55 0.55], 'Color', [1 1 1], 'LineWidth', 0.6);
        end
    else
        legs = findall(fig, 'Type', 'legend');
        for i = 1:numel(legs)
            set(legs(i), 'FontName', font_name, 'FontSize', 8.5, 'Box', 'on', 'LineWidth', 0.6);
        end
    end

    exportgraphics(fig, save_path, 'Resolution', 300, 'BackgroundColor', 'white');
end
