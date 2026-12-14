function sub_path = add_mission_manager(mdl_name, pos)
% ADD_MISSION_MANAGER Build closed-loop round-trip Mission Manager subsystem.
%
% Inputs:
%   x_true (12x1) : True plant state sampled at ts
%   ref_ext (4x1) : External reference (passed through when mission_cfg(1) == 0)
% Outputs:
%   x_ref (4x1)   : Active target reference sent to controller & logger
%   stop_sim (1)  : Asserted (1.0) once Tricopter returns to [0,0,0] and settles
%
% mission_cfg (10x1):
%   [mode, p1, p2, p3, p4, tol_pos, tol_vel, dwell_req, ts, t_delay]
%     mode == 0 : Passthrough ref_ext (legacy step scenarios)
%     mode == 1 : Task 1 — Go to fixed setpoint [p1; p2; p3; p4] -> return to [0;0;0;0] -> stop
%     mode == 2 : Task 2 — Climb [0;0;p2] -> rim [p1;0;p2] -> 360 deg orbit (period p3)
%                          -> center [0;0;p2] -> land [0;0;0;0] -> stop

    if nargin < 2 || isempty(pos)
        pos = [140, 100, 210, 165];
    end

    sub_path = [mdl_name '/Mission_Manager'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub_path, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub_path);

    add_block('simulink/Sources/In1',  [sub_path '/x_true'],   'Port', '1', 'Position', [30,  60, 60,  74]);
    add_block('simulink/Sources/In1',  [sub_path '/ref_ext'],  'Port', '2', 'Position', [30, 115, 60, 129]);
    add_block('simulink/Sinks/Out1',   [sub_path '/x_ref'],    'Port', '1', 'Position', [450,  75, 480,  89]);
    add_block('simulink/Sinks/Out1',   [sub_path '/stop_sim'], 'Port', '2', 'Position', [450, 165, 480, 179]);

    add_block('simulink/Discrete/Unit Delay', [sub_path '/Delay_MissionState'], ...
        'InitialCondition', 'zeros(4,1)', ...
        'SampleTime',       'ts', ...
        'Position',         [285, 220, 320, 255]);

    add_block('simulink/Sources/Constant', [sub_path '/Const_MissionCfg'], ...
        'Value',      'mission_cfg', ...
        'SampleTime', 'ts', ...
        'Position',   [30, 175, 115, 200]);

    fsm_blk = [sub_path '/Mission_FSM'];
    add_block('simulink/User-Defined Functions/MATLAB Function', fsm_blk, ...
        'Position', [200, 60, 340, 175]);
    set_emchart_script(fsm_blk, strjoin({
        'function [x_ref, m_state_next, stop_sim] = Mission_FSM(x_true, ref_ext, m_state, m_cfg)'
        '% Closed-loop discrete state machine for round-trip Tasks 1 & 2.'
        'mode      = m_cfg(1);'
        'p1        = m_cfg(2);'
        'p2        = m_cfg(3);'
        'p3        = m_cfg(4);'
        'p4        = m_cfg(5);'
        'tol_pos   = m_cfg(6);'
        'tol_vel   = m_cfg(7);'
        'dwell_req = m_cfg(8);'
        'ts_v      = m_cfg(9);'
        't_delay   = m_cfg(10);'
        ''
        'phase       = m_state(1);'
        'dwell_s     = m_state(2);'
        'orbit_theta = m_state(3);'
        'done        = m_state(4);'
        ''
        'pos = x_true(1:3);'
        'vel = x_true(7:9);'
        'spd = norm(vel);'
        'x_ref = ref_ext;'
        ''
        'if mode < 0.5'
        '    m_state_next = m_state;'
        '    stop_sim = 0.0;'
        '    return;'
        'end'
        ''
        'if done > 0.5'
        '    x_ref = zeros(4, 1);'
        '    m_state_next = m_state;'
        '    stop_sim = 1.0;'
        '    return;'
        'end'
        ''
        'if mode < 1.5'
        '    %% Task 1: Outbound to fixed setpoint [p1, p2, p3, p4] -> return to [0, 0, 0, 0]'
        '    tgt = [p1; p2; p3];'
        '    if phase < 0.5'
        '        x_ref = zeros(4, 1);'
        '        dwell_s = dwell_s + ts_v;'
        '        if dwell_s >= t_delay'
        '            phase = 1.0;'
        '            dwell_s = 0.0;'
        '        end'
        '    elseif phase < 1.5'
        '        x_ref = [p1; p2; p3; p4];'
        '        if norm(pos - tgt) <= tol_pos && spd <= 0.35'
        '            phase = 2.0;'
        '            dwell_s = 0.0;'
        '        end'
        '    else'
        '        x_ref = zeros(4, 1);'
        '        if norm(pos) <= tol_pos && spd <= tol_vel'
        '            dwell_s = dwell_s + ts_v;'
        '            if dwell_s >= dwell_req'
        '                done = 1.0;'
        '            end'
        '        else'
        '            dwell_s = 0.0;'
        '        end'
        '    end'
        'else'
        '    %% Task 2: Climb [0,0,z_alt] -> Rim [R,0,z_alt] -> 360 deg orbit -> Center -> Land [0,0,0]'
        '    R      = p1;'
        '    z_alt  = p2;'
        '    period = max(1.0, p3);'
        '    tol_wp = max(tol_pos, 0.14);'
        ''
        '    if phase < 0.5'
        '        x_ref = zeros(4, 1);'
        '        dwell_s = dwell_s + ts_v;'
        '        if dwell_s >= t_delay'
        '            phase = 1.0;'
        '            dwell_s = 0.0;'
        '        end'
        '    elseif phase < 1.5'
        '        x_ref = [0.0; 0.0; z_alt; 0.0];'
        '        if norm(pos - [0.0; 0.0; z_alt]) <= tol_pos'
        '            phase = 2.0;'
        '        end'
        '    elseif phase < 2.5'
        '        x_ref = [R; 0.0; z_alt; 0.0];'
        '        if norm(pos - [R; 0.0; z_alt]) <= tol_wp'
        '            phase = 3.0;'
        '            orbit_theta = 0.0;'
        '        end'
        '    elseif phase < 3.5'
        '        w_c = (2.0 * pi) / period;'
        '        orbit_theta = min(2.0 * pi, orbit_theta + w_c * ts_v);'
        '        x_ref = [R * cos(orbit_theta); R * sin(orbit_theta); z_alt; 0.0];'
        '        if orbit_theta >= (2.0 * pi - 1e-4) && norm(pos - [R; 0.0; z_alt]) <= 0.25'
        '            phase = 4.0;'
        '        end'
        '    elseif phase < 4.5'
        '        x_ref = [0.0; 0.0; z_alt; 0.0];'
        '        if norm(pos - [0.0; 0.0; z_alt]) <= tol_wp'
        '            phase = 5.0;'
        '            dwell_s = 0.0;'
        '        end'
        '    else'
        '        x_ref = zeros(4, 1);'
        '        if norm(pos) <= tol_pos && spd <= tol_vel'
        '            dwell_s = dwell_s + ts_v;'
        '            if dwell_s >= dwell_req'
        '                done = 1.0;'
        '            end'
        '        else'
        '            dwell_s = 0.0;'
        '        end'
        '    end'
        'end'
        ''
        'm_state_next = [phase; dwell_s; orbit_theta; done];'
        'stop_sim     = done;'
        'end'
    }, newline), struct('x_true', '12', 'ref_ext', '4', 'm_state', '4', 'm_cfg', '10', ...
                       'x_ref', '4', 'm_state_next', '4', 'stop_sim', '1'));

    add_line(sub_path, 'x_true/1',            'Mission_FSM/1');
    add_line(sub_path, 'ref_ext/1',           'Mission_FSM/2');
    add_line(sub_path, 'Delay_MissionState/1','Mission_FSM/3');
    add_line(sub_path, 'Const_MissionCfg/1',  'Mission_FSM/4');
    add_line(sub_path, 'Mission_FSM/1',       'x_ref/1');
    add_line(sub_path, 'Mission_FSM/2',       'Delay_MissionState/1');
    add_line(sub_path, 'Mission_FSM/3',       'stop_sim/1');

    Simulink.BlockDiagram.arrangeSystem(sub_path);
end

function set_emchart_script(blk_path, script_str, port_sizes)
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_path);
    if isempty(ch)
        error('Could not locate Stateflow.EMChart at %s', blk_path);
    end
    ch.Script = script_str;
    if nargin >= 3 && ~isempty(port_sizes)
        ds = ch.find('-isa', 'Stateflow.Data');
        for i = 1:numel(ds)
            if isfield(port_sizes, ds(i).Name)
                ds(i).Props.Array.Size = port_sizes.(ds(i).Name);
            end
        end
    end
end
