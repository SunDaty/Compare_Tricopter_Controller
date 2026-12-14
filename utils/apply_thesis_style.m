function palette = apply_thesis_style(fig, width_cm, height_cm, save_path)
% APPLY_THESIS_STYLE Apply uniform A4 publication styling (light theme) and optional 300-DPI PNG export.
%
% Usage:
%   palette = apply_thesis_style();
%   palette = apply_thesis_style(fig, 16, 10, 'figures/Fig_5_5_LQG_Trajectory.png');

    % Colorblind-safe & grayscale-distinguishable publication palette (Okabe-Ito inspired)
    palette.blue   = [0.00, 0.32, 0.68];
    palette.red    = [0.82, 0.16, 0.16];
    palette.green  = [0.00, 0.56, 0.34];
    palette.orange = [0.85, 0.45, 0.02];
    palette.purple = [0.48, 0.24, 0.64];
    palette.gray   = [0.45, 0.45, 0.45];
    palette.lgray  = [0.75, 0.75, 0.75];
    palette.black  = [0.10, 0.10, 0.10];

    if nargin < 1 || isempty(fig) || ~isgraphics(fig)
        return;
    end
    if nargin < 2 || isempty(width_cm)
        width_cm = 16.0;
    end
    if nargin < 3 || isempty(height_cm)
        height_cm = 9.5;
    end
    if nargin < 4
        save_path = '';
    end

    font_name = 'Times New Roman';

    % Override MATLAB R2026b Dark Theme on figure before setting explicit light colors
    if isprop(fig, 'Theme')
        try
            theme(fig, 'light');
        catch
            try
                fig.Theme = 'light';
            catch
            end
        end
    end

    set(fig, ...
        'Color',           'w', ...
        'InvertHardcopy',  'off', ...
        'Units',           'centimeters', ...
        'Position',        [2.0, 2.0, width_cm, height_cm], ...
        'PaperUnits',      'centimeters', ...
        'PaperSize',       [width_cm, height_cm], ...
        'PaperPosition',   [0, 0, width_cm, height_cm]);

    axs = findall(fig, 'Type', 'axes');
    for i = 1:numel(axs)
        ax = axs(i);
        set(ax, ...
            'Color',         'w', ...
            'XColor',        [0.10 0.10 0.10], ...
            'YColor',        [0.10 0.10 0.10], ...
            'ZColor',        [0.10 0.10 0.10], ...
            'FontName',      font_name, ...
            'FontSize',      10.5, ...
            'LineWidth',     0.85, ...
            'Box',           'on', ...
            'XGrid',         'on', ...
            'YGrid',         'on', ...
            'GridAlpha',     0.25, ...
            'GridColor',     [0.35 0.35 0.35], ...
            'TickDir',       'in');
        if ~isempty(ax.Title)
            set(ax.Title,  'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold', 'Color', [0.08 0.08 0.08]);
        end
        if ~isempty(ax.XLabel)
            set(ax.XLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0.08 0.08 0.08]);
        end
        if ~isempty(ax.YLabel)
            set(ax.YLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0.08 0.08 0.08]);
        end
        if ~isempty(ax.ZLabel)
            set(ax.ZLabel, 'FontName', font_name, 'FontSize', 10.5, 'Color', [0.08 0.08 0.08]);
        end
    end

    tlos = findall(fig, 'Type', 'tiledlayout');
    for i = 1:numel(tlos)
        if ~isempty(tlos(i).Title)
            set(tlos(i).Title, 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.08 0.08 0.08]);
        end
    end

    legs = findall(fig, 'Type', 'legend');
    for i = 1:numel(legs)
        set(legs(i), ...
            'FontName',  font_name, ...
            'FontSize',  9.5, ...
            'Box',       'on', ...
            'TextColor', [0.08 0.08 0.08], ...
            'EdgeColor', [0.72 0.72 0.72], ...
            'Color',     [1 1 1]);
    end

    if ~isempty(save_path)
        out_dir = fileparts(save_path);
        if ~isempty(out_dir) && ~isfolder(out_dir)
            mkdir(out_dir);
        end
        exportgraphics(fig, save_path, 'Resolution', 300, 'BackgroundColor', 'white');
    end
end
