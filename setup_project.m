function varargout = setup_project()
% SETUP_PROJECT Configure MATLAB search paths for the Tricopter control project.
%
% Usage:
%   setup_project;
%   proj_root = setup_project();

    proj_root = fileparts(mfilename('fullpath'));

    rel_dirs = {
        'plant'
        fullfile('controllers', 'lqi')
        fullfile('controllers', 'lqg')
        fullfile('controllers', 'fuzzy')
        fullfile('controllers', 'mpc')
        'models'
        'utils'
        'benchmark'
    };

    for i = 1:numel(rel_dirs)
        d = fullfile(proj_root, rel_dirs{i});
        if isfolder(d)
            addpath(d);
        end
    end

    if nargout > 0
        varargout{1} = proj_root;
    end
end
