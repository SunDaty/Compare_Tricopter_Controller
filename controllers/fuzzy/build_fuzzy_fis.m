function [fis, fis_path] = build_fuzzy_fis()
% BUILD_FUZZY_FIS Construct a gap-free 49-rule zero-order Sugeno FIS for Tricopter PD.
%
% Inputs  : e, de normalized to [-1, 1] with 7 symmetric triangular MFs
%           {NB, NM, NS, Z, PS, PM, PB} centered at linspace(-1, 1, 7).
% Output  : u normalized to [-1, 1] with 7 singleton constants.
% Rules   : 7x7 = 49 symmetric MacVicar-Whelan rules matching Report Table 5.1.

    proj_root = setup_project();
    fuzzy_dir = fullfile(proj_root, 'controllers', 'fuzzy');
    if ~isfolder(fuzzy_dir)
        mkdir(fuzzy_dir);
    end

    fis = sugfis('Name', 'tricopter_sugeno_49');
    fis.AndMethod          = 'prod';
    fis.OrMethod           = 'probor';
    fis.ImplicationMethod  = 'prod';
    fis.AggregationMethod  = 'sum';
    fis.DefuzzificationMethod = 'wtaver';

    fis = addInput(fis, [-1, 1], 'Name', 'e');
    fis = addInput(fis, [-1, 1], 'Name', 'de');
    fis = addOutput(fis, [-1, 1], 'Name', 'u');

    labels  = {'NB', 'NM', 'NS', 'Z', 'PS', 'PM', 'PB'};
    centers = linspace(-1, 1, 7);
    delta   = centers(2) - centers(1);

    for i = 1:7
        a = max(-1, centers(i) - delta);
        b = centers(i);
        c = min(1, centers(i) + delta);
        fis = addMF(fis, 'e',  'trimf',    [a, b, c],  'Name', labels{i});
        fis = addMF(fis, 'de', 'trimf',    [a, b, c],  'Name', labels{i});
        fis = addMF(fis, 'u',  'constant', centers(i), 'Name', labels{i});
    end

    rules = zeros(49, 5);
    idx   = 0;
    for ie = 1:7
        for ide = 1:7
            idx = idx + 1;
            out_idx = min(7, max(1, ie + ide - 4));
            rules(idx, :) = [ie, ide, out_idx, 1, 1];
        end
    end
    fis = addRule(fis, rules);

    % Verify complete domain coverage (no NaN or dead zones)
    [ee, dde] = meshgrid(linspace(-1, 1, 41), linspace(-1, 1, 41));
    u_grid = evalfis(fis, [ee(:), dde(:)]);
    assert(~any(isnan(u_grid)), 'FIS produced NaN over [-1, 1]^2 domain.');

    fis_path = fullfile(fuzzy_dir, 'tricopter_sugeno_49.fis');
    writeFIS(fis, fis_path);
end
