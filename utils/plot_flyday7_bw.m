function out_files = plot_flyday7_bw(show_on_screen)
% PLOT_FLYDAY7_BW Generate monochrome IEEE 300-DPI English figures from FLYDAY_7 flight logs.
%
% Inputs:
%   - CSV extracts in FLYDAY_7/extracted/{alt,att,rcou,vibe}.csv (90 s hover, 10 Hz)
%   - ArduPilot DataFlash log FLYDAY_7/2026-12-01 14-07-40.bin (2018 Hz GYR, 400 Hz RATE & PIDY)
%
% Outputs (saved to figures/pbl6_en/):
%   1. fig_flyday7_attitude_bw.png   (Roll, Pitch, Yaw tracking)
%   2. fig_flyday7_pwm_alt_bw.png    (Altitude, Motor PWM C1/C2/C4, Tail Servo C7)
%   3. fig_flyday7_vibration_bw.png  (3-axis IMU vibration & normalized throttle)
%   4. fig_flyday7_gyro_fft_bw.png   (Welch PSD: Pre-filter Gyro vs Post-filter Rate)
%   5. fig_flyday7_pid_yaw_bw.png    (Yaw rate PID terms & rate tracking excerpt)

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

    k0 = [0.00 0.00 0.00];
    k2 = [0.22 0.22 0.22];
    k3 = [0.35 0.35 0.35];
    k4 = [0.48 0.48 0.48];

    %% 1. Load 10 Hz Extracted CSV Flight Window (90 s: t_log = 496.06 .. 585.96 s)
    T_alt  = readtable(fullfile(csv_dir, 'alt.csv'));
    T_att  = readtable(fullfile(csv_dir, 'att.csv'));
    T_rcou = readtable(fullfile(csv_dir, 'rcou.csv'));
    T_vibe = readtable(fullfile(csv_dir, 'vibe.csv'));

    t_rel = T_alt.t_rel_s;
    t0_log = T_alt.t_log_s(1) - t_rel(1);

    %% Fig A: Attitude Tracking (Roll, Pitch, Yaw)
    f1  = figure('Name', 'FLYDAY7 Attitude BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl1 = tiledlayout(f1, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1_1 = nexttile(tl1); hold(ax1_1, 'on');
    plot(ax1_1, T_att.t_rel_s, T_att.Roll_deg,    '-',  'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'Actual');
    plot(ax1_1, T_att.t_rel_s, T_att.DesRoll_deg, '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Desired');
    xline(ax1_1, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    text(ax1_1, 9.0,  8.6, 'Takeoff',      'FontName', 'Times New Roman', 'FontSize', 9.0, 'FontAngle', 'italic', 'HorizontalAlignment', 'center');
    text(ax1_1, 31.0, 8.6, 'Steady Hover', 'FontName', 'Times New Roman', 'FontSize', 9.0, 'FontAngle', 'italic', 'HorizontalAlignment', 'center');
    ylim(ax1_1, [-5.0, 10.5]);
    ylabel(ax1_1, 'Roll (deg)');
    legend(ax1_1, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax1_1, 'off');

    ax1_2 = nexttile(tl1); hold(ax1_2, 'on');
    plot(ax1_2, T_att.t_rel_s, T_att.Pitch_deg,    '-',  'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'Actual');
    plot(ax1_2, T_att.t_rel_s, T_att.DesPitch_deg, '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Desired');
    xline(ax1_2, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ylim(ax1_2, [-7.5, 7.5]);
    ylabel(ax1_2, 'Pitch (deg)');
    legend(ax1_2, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax1_2, 'off');

    ax1_3 = nexttile(tl1); hold(ax1_3, 'on');
    plot(ax1_3, T_att.t_rel_s, T_att.Yaw_deg,    '-',  'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'Actual');
    plot(ax1_3, T_att.t_rel_s, T_att.DesYaw_deg, '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Desired');
    xline(ax1_3, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ylim(ax1_3, [215, 345]);
    xlabel(ax1_3, 'Time (s)');
    ylabel(ax1_3, 'Yaw (deg)');
    legend(ax1_3, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax1_3, 'off');

    linkaxes([ax1_1, ax1_2, ax1_3], 'x'); xlim(ax1_1, [0, 90]);
    fp1 = fullfile(out_dir, 'fig_flyday7_attitude_bw.png');
    apply_bw_style(f1, 16.0, 12.0, fp1);
    if ~show_on_screen, close(f1); end

    %% Fig B: Altitude, Motor PWMs (C1, C2, C4), Tail Servo PWM (C7)
    f2  = figure('Name', 'FLYDAY7 PWM Alt BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl2 = tiledlayout(f2, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax2_1 = nexttile(tl2); hold(ax2_1, 'on');
    plot(ax2_1, T_alt.t_rel_s, T_alt.Alt_m,  '-',  'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'Actual');
    plot(ax2_1, T_alt.t_rel_s, T_alt.DAlt_m, '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Desired');
    xline(ax2_1, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    text(ax2_1, 9.0,  4.35, 'Takeoff',      'FontName', 'Times New Roman', 'FontSize', 9.0, 'FontAngle', 'italic', 'HorizontalAlignment', 'center');
    text(ax2_1, 31.0, 4.35, 'Steady Hover', 'FontName', 'Times New Roman', 'FontSize', 9.0, 'FontAngle', 'italic', 'HorizontalAlignment', 'center');
    ylim(ax2_1, [0, 4.8]);
    ylabel(ax2_1, 'Altitude (m)');
    legend(ax2_1, 'Location', 'southeast', 'NumColumns', 2);
    hold(ax2_1, 'off');

    ax2_2 = nexttile(tl2); hold(ax2_2, 'on');
    plot(ax2_2, T_rcou.t_rel_s, T_rcou.C1_PWM_us, '-',  'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'C1 (Front-Right)');
    plot(ax2_2, T_rcou.t_rel_s, T_rcou.C2_PWM_us, '--', 'Color', k2, 'LineWidth', 1.3, 'DisplayName', 'C2 (Front-Left)');
    plot(ax2_2, T_rcou.t_rel_s, T_rcou.C4_PWM_us, '-.', 'Color', k4, 'LineWidth', 1.3, 'DisplayName', 'C4 (Tail)');
    xline(ax2_2, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ylim(ax2_2, [1050, 1980]);
    ylabel(ax2_2, 'Motor PWM (\mus)');
    legend(ax2_2, 'Location', 'southeast', 'NumColumns', 3);
    hold(ax2_2, 'off');

    ax2_3 = nexttile(tl2); hold(ax2_3, 'on');
    yline(ax2_3, 1500, ':', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Neutral (1500 \mus)');
    plot(ax2_3, T_rcou.t_rel_s, T_rcou.C7_Servo_PWM_us, '-', 'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'C7 (Tail Servo)');
    xline(ax2_3, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ylim(ax2_3, [1330, 1545]);
    xlabel(ax2_3, 'Time (s)');
    ylabel(ax2_3, 'Servo PWM (\mus)');
    legend(ax2_3, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax2_3, 'off');

    linkaxes([ax2_1, ax2_2, ax2_3], 'x'); xlim(ax2_1, [0, 90]);
    fp2 = fullfile(out_dir, 'fig_flyday7_pwm_alt_bw.png');
    apply_bw_style(f2, 16.0, 12.0, fp2);
    if ~show_on_screen, close(f2); end

    %% Fig C: 3-Axis Vibration & Normalized Throttle
    f3  = figure('Name', 'FLYDAY7 Vibration Throttle BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl3 = tiledlayout(f3, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax3_1 = nexttile(tl3); hold(ax3_1, 'on');
    plot(ax3_1, T_vibe.t_rel_s, T_vibe.VibeX_mps2, '-',  'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'Vibe X');
    plot(ax3_1, T_vibe.t_rel_s, T_vibe.VibeY_mps2, '--', 'Color', k2, 'LineWidth', 1.3, 'DisplayName', 'Vibe Y');
    plot(ax3_1, T_vibe.t_rel_s, T_vibe.VibeZ_mps2, '-.', 'Color', k4, 'LineWidth', 1.3, 'DisplayName', 'Vibe Z');
    yline(ax3_1, 15.0, ':', 'Color', k3, 'LineWidth', 1.1, 'DisplayName', 'Warning Limit (15 m/s^2)');
    xline(ax3_1, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ylim(ax3_1, [0, 18.0]);
    ylabel(ax3_1, 'Vibration (m/s^2)');
    legend(ax3_1, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax3_1, 'off');

    ax3_2 = nexttile(tl3); hold(ax3_2, 'on');
    hov_mask = T_alt.t_rel_s >= 18.0;
    tho_mean = mean(T_alt.ThO_norm(hov_mask));
    plot(ax3_2, T_alt.t_rel_s, T_alt.ThO_norm, '-', 'Color', k0, 'LineWidth', 1.4, 'DisplayName', 'Throttle (ThO)');
    yline(ax3_2, tho_mean, '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', sprintf('Hover Mean (%.3f)', tho_mean));
    xline(ax3_2, 18.0, ':', 'Color', k4, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ylim(ax3_2, [0, 0.95]);
    xlabel(ax3_2, 'Time (s)');
    ylabel(ax3_2, 'Throttle (norm.)');
    legend(ax3_2, 'Location', 'southeast');
    hold(ax3_2, 'off');

    linkaxes([ax3_1, ax3_2], 'x'); xlim(ax3_1, [0, 90]);
    fp3 = fullfile(out_dir, 'fig_flyday7_vibration_bw.png');
    apply_bw_style(f3, 16.0, 10.0, fp3);
    if ~show_on_screen, close(f3); end

    %% 2. Parse Raw ArduPilot DataFlash .bin for High-Rate Gyro FFT & Yaw PID
    fprintf('Parsing FLYDAY_7 DataFlash log (%s) for GYR/RATE/PIDY ...\n', bin_path);
    tic;
    [gyr, rate, pidy] = parse_ardupilot_bin(bin_path, t0_log + 18.0, t0_log + 90.0);
    fprintf('  Parsed in %.2f s: GYR(I=0)=%d, RATE=%d, PIDY=%d samples.\n', ...
        toc, numel(gyr.t), numel(rate.t), numel(pidy.t));

    % Effective sample rates in steady hover
    fs_gyr  = 1.0 / median(diff(gyr.t));
    fs_rate = 1.0 / median(diff(rate.t));
    fprintf('  Effective sample rates: GYR = %.1f Hz, RATE = %.1f Hz\n', fs_gyr, fs_rate);

    % Welch PSD in unified unit: (deg/s)^2 / Hz -> dB
    gyr_dps  = rad2deg(gyr.xyz);   % [N x 3] deg/s
    rate_dps = rate.rpy;           % [N x 3] deg/s (ArduPilot RATE R, P, Y are deg/s)

    [P_gyr,  f_gyr]  = pwelch(gyr_dps  - mean(gyr_dps, 1),  hann(2048), 1024, 2048, fs_gyr);
    [P_rate, f_rate] = pwelch(rate_dps - mean(rate_dps, 1), hann(512),  256,  512,  fs_rate);

    %% Fig D: Gyro FFT / Welch PSD (Pre-filter 2018 Hz vs Post-filter 400 Hz)
    f4  = figure('Name', 'FLYDAY7 Gyro PSD BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl4 = tiledlayout(f4, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    axis_lbls = {'(a) Roll Axis (X)', '(b) Pitch Axis (Y)', '(c) Yaw Axis (Z)'};
    for k = 1:3
        ax4 = nexttile(tl4); hold(ax4, 'on');
        mask_g = f_gyr <= 350;
        mask_r = f_rate <= 200;
        plot(ax4, f_gyr(mask_g),  10*log10(P_gyr(mask_g, k)  + 1e-12), '-',  'Color', k0, 'LineWidth', 1.3, 'DisplayName', sprintf('Pre-filter Gyro (%.0f Hz)', fs_gyr));
        plot(ax4, f_rate(mask_r), 10*log10(P_rate(mask_r, k) + 1e-12), '--', 'Color', k3, 'LineWidth', 1.3, 'DisplayName', sprintf('Post-filter Rate (%.0f Hz)', fs_rate));
        xlim(ax4, [0, 350]);
        ylabel(ax4, 'PSD (dB)');
        title(ax4, axis_lbls{k});
        legend(ax4, 'Location', 'northeast', 'NumColumns', 2);
        hold(ax4, 'off');
        if k == 3
            xlabel(ax4, 'Frequency (Hz)');
        end
    end

    fp4 = fullfile(out_dir, 'fig_flyday7_gyro_fft_bw.png');
    apply_bw_style(f4, 16.0, 12.0, fp4);
    if ~show_on_screen, close(f4); end

    %% Fig E: Yaw Rate PID Time-Domain Excerpt (t_rel = 30 .. 50 s)
    t_pid_rel = pidy.t - t0_log;
    m_pid     = (t_pid_rel >= 30.0) & (t_pid_rel <= 50.0);
    tp        = t_pid_rel(m_pid);
    pid_out   = pidy.P(m_pid) + pidy.I(m_pid) + pidy.D(m_pid) + pidy.FF(m_pid);

    f5  = figure('Name', 'FLYDAY7 Yaw PID BW', 'NumberTitle', 'off', 'Visible', vis_str);
    tl5 = tiledlayout(f5, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax5_1 = nexttile(tl5); hold(ax5_1, 'on');
    plot(ax5_1, tp, pidy.P(m_pid), '-',  'Color', k0, 'LineWidth', 1.3, 'DisplayName', 'P term');
    plot(ax5_1, tp, pidy.I(m_pid), '--', 'Color', k2, 'LineWidth', 1.3, 'DisplayName', 'I term');
    plot(ax5_1, tp, pid_out,       '-.', 'Color', k4, 'LineWidth', 1.3, 'DisplayName', 'Total Output');
    ylabel(ax5_1, 'PID Output (norm.)');
    title(ax5_1, '(a) Yaw Rate PID Components');
    legend(ax5_1, 'Location', 'northeast', 'NumColumns', 3);
    hold(ax5_1, 'off');

    ax5_2 = nexttile(tl5); hold(ax5_2, 'on');
    plot(ax5_2, tp, rad2deg(pidy.Act(m_pid)), '-',  'Color', k0, 'LineWidth', 1.3, 'DisplayName', 'Actual Rate');
    plot(ax5_2, tp, rad2deg(pidy.Tar(m_pid)), '--', 'Color', k3, 'LineWidth', 1.2, 'DisplayName', 'Target Rate');
    xlabel(ax5_2, 'Time (s)');
    ylabel(ax5_2, 'Yaw Rate (deg/s)');
    title(ax5_2, '(b) Yaw Rate Tracking');
    legend(ax5_2, 'Location', 'northeast', 'NumColumns', 2);
    hold(ax5_2, 'off');

    linkaxes([ax5_1, ax5_2], 'x'); xlim(ax5_1, [30, 50]);
    fp5 = fullfile(out_dir, 'fig_flyday7_pid_yaw_bw.png');
    apply_bw_style(f5, 16.0, 10.0, fp5);
    if ~show_on_screen, close(f5); end

    out_files = {fp1, fp2, fp3, fp4, fp5};
    fprintf('Exported %d monochrome FLYDAY_7 figures to %s\n', numel(out_files), out_dir);
end

function [gyr, rate, pidy] = parse_ardupilot_bin(bin_path, t_start_s, t_end_s)
    fid = fopen(bin_path, 'rb');
    assert(fid > 0, 'Cannot open %s', bin_path);
    raw = fread(fid, Inf, '*uint8');
    fclose(fid);

    n = numel(raw);
    fmt_len  = zeros(256, 1, 'uint16');
    fmt_name = cell(256, 1);

    id_gyr = 0; id_rate = 0; id_pidy = 0;

    max_gyr  = 900000;
    max_rate = 150000;
    max_pidy = 150000;
    gyr_off  = zeros(max_gyr,  1, 'uint32'); n_gyr  = 0;
    rate_off = zeros(max_rate, 1, 'uint32'); n_rate = 0;
    pidy_off = zeros(max_pidy, 1, 'uint32'); n_pidy = 0;

    pos = 1;
    while pos + 2 <= n
        if raw(pos) ~= 163 || raw(pos + 1) ~= 149  % 0xA3, 0x95
            pos = pos + 1;
            continue;
        end
        mtype = raw(pos + 2);
        if mtype == 128  % 0x80 FMT
            if pos + 88 > n, break; end
            tid  = double(raw(pos + 3)) + 1;
            mlen = double(raw(pos + 4));
            nm_b = raw(pos + 5 : pos + 8);
            nm   = char(nm_b(nm_b ~= 0).');
            fmt_len(tid)  = uint16(mlen);
            fmt_name{tid} = nm;
            if strcmp(nm, 'GYR'),  id_gyr  = mtype; end %#ok<NASGU>
            if strcmp(nm, 'GYR'),  id_gyr  = double(raw(pos + 3)); end
            if strcmp(nm, 'RATE'), id_rate = double(raw(pos + 3)); end
            if strcmp(nm, 'PIDY'), id_pidy = double(raw(pos + 3)); end
            pos = pos + 89;
        else
            mlen = double(fmt_len(double(mtype) + 1));
            if mlen == 0 || pos + mlen - 1 > n
                pos = pos + 1;
                continue;
            end
            mt = double(mtype);
            if mt == id_gyr
                if raw(pos + 11) == 0  % Instance I == 0
                    n_gyr = n_gyr + 1;
                    gyr_off(n_gyr) = uint32(pos);
                end
            elseif mt == id_rate
                n_rate = n_rate + 1;
                rate_off(n_rate) = uint32(pos);
            elseif mt == id_pidy
                n_pidy = n_pidy + 1;
                pidy_off(n_pidy) = uint32(pos);
            end
            pos = pos + mlen;
        end
    end

    % Decode GYR (Q B Q f f f -> TimeUS at +3..+10, GyrXYZ at +20..+31)
    gyr_off = gyr_off(1:n_gyr);
    t_g = extract_u64(raw, gyr_off, 3) * 1e-6;
    mg  = (t_g >= t_start_s) & (t_g <= t_end_s);
    gyr_off = gyr_off(mg);
    gyr.t   = t_g(mg);
    gyr.xyz = [extract_f32(raw, gyr_off, 20), extract_f32(raw, gyr_off, 24), extract_f32(raw, gyr_off, 28)];

    % Decode RATE (Q 13*f -> TimeUS +3, R +15, P +27, Y +39)
    rate_off = rate_off(1:n_rate);
    t_r = extract_u64(raw, rate_off, 3) * 1e-6;
    mr  = (t_r >= t_start_s) & (t_r <= t_end_s);
    rate_off = rate_off(mr);
    rate.t   = t_r(mr);
    rate.rpy = [extract_f32(raw, rate_off, 15), extract_f32(raw, rate_off, 27), extract_f32(raw, rate_off, 39)];

    % Decode PIDY (Q 10*f B -> TimeUS +3, Tar +11, Act +15, Err +19, P +23, I +27, D +31, FF +35)
    pidy_off = pidy_off(1:n_pidy);
    t_p = extract_u64(raw, pidy_off, 3) * 1e-6;
    mp  = (t_p >= t_start_s) & (t_p <= t_end_s);
    pidy_off = pidy_off(mp);
    pidy.t   = t_p(mp);
    pidy.Tar = extract_f32(raw, pidy_off, 11);
    pidy.Act = extract_f32(raw, pidy_off, 15);
    pidy.P   = extract_f32(raw, pidy_off, 23);
    pidy.I   = extract_f32(raw, pidy_off, 27);
    pidy.D   = extract_f32(raw, pidy_off, 31);
    pidy.FF  = extract_f32(raw, pidy_off, 35);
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

function apply_bw_style(fig, width_cm, height_cm, save_path)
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
        set(ax, ...
            'Color', 'w', 'XColor', [0 0 0], 'YColor', [0 0 0], ...
            'FontName', font_name, 'FontSize', 10.5, 'LineWidth', 0.8, ...
            'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', ...
            'GridAlpha', 0.20, 'GridColor', [0.35 0.35 0.35], 'TickDir', 'in');
        if ~isempty(ax.Title)
            set(ax.Title,  'FontName', font_name, 'FontSize', 10.5, 'FontWeight', 'bold', 'Color', [0 0 0]);
        end
        if ~isempty(ax.XLabel)
            set(ax.XLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0 0 0]);
        end
        if ~isempty(ax.YLabel)
            set(ax.YLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0 0 0]);
        end
    end

    legs = findall(fig, 'Type', 'legend');
    for i = 1:numel(legs)
        set(legs(i), ...
            'FontName', font_name, 'FontSize', 9.0, ...
            'Box', 'on', 'TextColor', [0 0 0], ...
            'EdgeColor', [0.45 0.45 0.45], 'Color', [1 1 1]);
    end

    exportgraphics(fig, save_path, 'Resolution', 300, 'BackgroundColor', 'white');
end
