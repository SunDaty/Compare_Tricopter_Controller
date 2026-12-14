function ensure_fresh_models(target_model)
% ENSURE_FRESH_MODELS Reload project .slx models if updated on disk since loaded in RAM.
% Prevents Simulink Desktop from running stale cached diagrams (or throwing
% "changed on disk since it was loaded") when .slx files are rebuilt externally.

    project_models = {'Tricopter_LQG', 'Tricopter_LQI', 'Tricopter_Fuzzy_PD', 'Tricopter_MPC'};
    for i = 1:numel(project_models)
        mdl = project_models{i};
        if ~bdIsLoaded(mdl)
            continue;
        end
        if ~strcmp(get_param(mdl, 'Dirty'), 'off')
            continue;
        end
        if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
            continue;
        end

        slx_path = which([mdl '.slx']);
        if isempty(slx_path)
            continue;
        end
        finfo = dir(slx_path);
        if isempty(finfo)
            continue;
        end

        is_stale = false;
        try
            lmd_str   = get_param(mdl, 'LastModifiedDate');
            dt_loaded = datetime(strtrim(lmd_str), 'InputFormat', 'eee MMM dd HH:mm:ss yyyy', 'Locale', 'en_US');
            dt_disk   = datetime(finfo(1).datenum, 'ConvertFrom', 'datenum');
            if (dt_disk - dt_loaded) > seconds(5)
                is_stale = true;
            end
        catch
        end

        % Structural safeguard matching current 4-controller architecture
        if ~is_stale
            if getSimulinkBlockHandle([mdl '/Mission_Manager']) <= 0
                is_stale = true;
            elseif strcmp(mdl, 'Tricopter_Fuzzy_PD') && ...
                    (getSimulinkBlockHandle('Tricopter_Fuzzy_PD/Fuzzy_PD_Controller/Const_tauf') <= 0 || ...
                     getSimulinkBlockHandle('Tricopter_Fuzzy_PD/Fuzzy_PD_Controller/Const_tauf_xy') <= 0)
                is_stale = true;
            elseif strcmp(mdl, 'Tricopter_MPC') && ...
                    getSimulinkBlockHandle('Tricopter_MPC/MPC_Controller/MPC_QP_Step') <= 0
                is_stale = true;
            end
        end

        if is_stale
            fprintf('[ensure_fresh_models] Closing stale in-memory model ''%s'' to reload updated disk .slx.\n', mdl);
            close_system(mdl, 0);
        end
    end

    if nargin >= 1 && ~isempty(target_model) && ~bdIsLoaded(target_model)
        load_system(target_model);
    end
end
