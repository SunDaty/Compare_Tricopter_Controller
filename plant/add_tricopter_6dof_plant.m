function sub_path = add_tricopter_6dof_plant(mdl_name, pos)
% ADD_TRICOPTER_6DOF_PLANT Build reusable 16-state 6-DOF Nonlinear + Mixer plant subsystem.
%
% Inputs:
%   u_in (4x1)         : [dT; Mx; My; d_alpha] perturbations around hover
% Outputs:
%   x_true (12x1)      : [x, y, z, phi, theta, psi, vx, vy, vz, p, q, r]' (ENU/FLU Z-up)
%   w_rotors (3x1)     : Actual BLDC speeds [w1; w2; w3] (rad/s)
%   alpha_actual (1x1) : Actual tail servo tilt angle (rad)

    if nargin < 2 || isempty(pos)
        pos = [530, 80, 670, 155];
    end

    sub_path = [mdl_name '/Tricopter_6DOF_Plant'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub_path, 'Position', pos);
    Simulink.SubSystem.deleteContents(sub_path);

    %% Ports & Parameter Constant
    add_block('simulink/Sources/In1',  [sub_path '/u_in'],         'Port', '1', 'Position', [30,  85,  60,  99]);
    add_block('simulink/Sinks/Out1',   [sub_path '/x_true'],       'Port', '1', 'Position', [820, 113, 850, 127]);
    add_block('simulink/Sinks/Out1',   [sub_path '/w_rotors'],     'Port', '2', 'Position', [820,  33, 850,  47]);
    add_block('simulink/Sinks/Out1',   [sub_path '/alpha_actual'], 'Port', '3', 'Position', [820, 213, 850, 227]);

    add_block('simulink/Sources/Constant', [sub_path '/Const_Params'], ...
        'Value',    'p_nl', ...
        'Position', [30, 200, 80, 225]);

    %% 1. Tricopter Mixer
    mixer_blk = [sub_path '/Tricopter_Mixer'];
    add_block('simulink/User-Defined Functions/MATLAB Function', mixer_blk, ...
        'Position', [130, 70, 240, 130]);
    set_emchart_script(mixer_blk, strjoin({
        'function [w_cmd, alpha_cmd] = Tricopter_Mixer(u_cmd, p_nl)'
        '% Y-frame 120 deg closed-form allocation (ENU/FLU Z-up, M1=CW, M2=CCW, M3=CW).'
        'L          = p_nl(6);'
        'kF         = p_nl(7);'
        'F_hover    = p_nl(9);'
        'alpha_trim = p_nl(10);'
        'alpha_max  = p_nl(11);'
        'w_min      = p_nl(12);'
        'w_max      = p_nl(13);'
        ''
        'T_c       = max(0.0, F_hover + u_cmd(1));'
        'Mx_c      = u_cmd(2);'
        'My_c      = u_cmd(3);'
        'alpha_cmd = max(-alpha_max, min(alpha_max, alpha_trim + u_cmd(4)));'
        'ca        = max(0.5, cos(alpha_cmd));'
        ''
        'F1 = (1.0/3.0)*T_c - Mx_c/(sqrt(3.0)*L) - My_c/(3.0*L);'
        'F2 = (1.0/3.0)*T_c + Mx_c/(sqrt(3.0)*L) - My_c/(3.0*L);'
        'F3 = ((1.0/3.0)*T_c + (2.0/(3.0*L))*My_c) / ca;'
        ''
        'F_min = kF * w_min * w_min;'
        'F_max = kF * w_max * w_max;'
        'F_vec = [F1; F2; F3];'
        'w_cmd = zeros(3, 1);'
        'for i = 1:3'
        '    Fi = max(F_min, min(F_max, F_vec(i)));'
        '    w_cmd(i) = sqrt(Fi / kF);'
        'end'
        'end'
    }, newline), struct('u_cmd', '4', 'p_nl', '13', 'w_cmd', '3', 'alpha_cmd', '1'));

    %% 2. Rotor & Tail Servo 1st-Order Actuator Dynamics
    add_block('simulink/Math Operations/Sum', [sub_path '/Sum_Rotor'], ...
        'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [285, 55, 305, 95]);
    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_TauM'], ...
        'Gain', '1 / tau_motor', 'Position', [330, 60, 380, 90]);
    add_block('simulink/Continuous/Integrator', [sub_path '/Int_Rotors'], ...
        'InitialCondition', 'w_hover * ones(3,1)', 'Position', [405, 60, 435, 90]);

    add_block('simulink/Math Operations/Sum', [sub_path '/Sum_Servo'], ...
        'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [285, 145, 305, 185]);
    add_block('simulink/Math Operations/Gain', [sub_path '/Gain_TauS'], ...
        'Gain', '1 / tau_servo', 'Position', [330, 150, 380, 180]);
    add_block('simulink/Continuous/Integrator', [sub_path '/Int_Servo'], ...
        'InitialCondition',     'alpha_trim', ...
        'LimitOutput',          'on', ...
        'LowerSaturationLimit', '-alpha_max', ...
        'UpperSaturationLimit', 'alpha_max', ...
        'Position',             [405, 150, 435, 180]);

    %% 3. Forward Rotor Aerodynamics (Forces & Moments in Body Frame)
    aero_blk = [sub_path '/Aero_Forces_Moments'];
    add_block('simulink/User-Defined Functions/MATLAB Function', aero_blk, ...
        'Position', [490, 75, 600, 155]);
    set_emchart_script(aero_blk, strjoin({
        'function [F_B, M_B] = Aero_Forces_Moments(w_act, alpha_act, p_nl)'
        '% Forward body forces & moments from rotor speeds and tail tilt.'
        'L  = p_nl(6);'
        'kF = p_nl(7);'
        'kM = p_nl(8);'
        ''
        'F1 = kF * w_act(1)^2; F2 = kF * w_act(2)^2; F3 = kF * w_act(3)^2;'
        'Q1 = kM * w_act(1)^2; Q2 = kM * w_act(2)^2; Q3 = kM * w_act(3)^2;'
        ''
        'ca = cos(alpha_act);'
        'sa = sin(alpha_act);'
        ''
        'F_B = zeros(3, 1);'
        'F_B(1) = 0.0;'
        'F_B(2) = F3 * sa;'
        'F_B(3) = F1 + F2 + F3 * ca;'
        ''
        'M_B = zeros(3, 1);'
        'M_B(1) = (sqrt(3.0) / 2.0) * L * (F2 - F1);'
        'M_B(2) = -0.5 * L * (F1 + F2) + L * F3 * ca + Q3 * sa;'
        'M_B(3) = -L * F3 * sa + (Q1 - Q2 + Q3 * ca);'
        'end'
    }, newline), struct('w_act', '3', 'alpha_act', '1', 'p_nl', '13', 'F_B', '3', 'M_B', '3'));

    %% 4. Rigid-Body 6-DOF Newton-Euler Equations
    rb_blk = [sub_path '/RigidBody_6DOF'];
    add_block('simulink/User-Defined Functions/MATLAB Function', rb_blk, ...
        'Position', [645, 75, 745, 155]);
    set_emchart_script(rb_blk, strjoin({
        'function x_dot = RigidBody_6DOF(x, F_B, M_B, p_nl)'
        '% 6-DOF Newton-Euler dynamics in ENU/FLU Z-up Earth frame.'
        'm  = p_nl(1); g  = p_nl(2);'
        'Ix = p_nl(3); Iy = p_nl(4); Iz = p_nl(5);'
        ''
        'phi = x(4); th = x(5); psi = x(6);'
        'vx  = x(7); vy = x(8); vz  = x(9);'
        'pr  = x(10); qr = x(11); rr = x(12);'
        ''
        'cph = cos(phi); sph = sin(phi);'
        'cth = cos(th);  sth = sin(th);'
        'cps = cos(psi); sps = sin(psi);'
        ''
        'R_B2E = [cps*cth, cps*sth*sph - sps*cph, cps*sth*cph + sps*sph;'
        '         sps*cth, sps*sth*sph + cps*cph, sps*sth*cph - cps*sph;'
        '        -sth,     cth*sph,               cth*cph];'
        ''
        'acc = (R_B2E * F_B) / m + [0.0; 0.0; -g];'
        ''
        'cth_safe = cth;'
        'if abs(cth_safe) < 1e-6'
        '    if cth_safe >= 0'
        '        cth_safe = 1e-6;'
        '    else'
        '        cth_safe = -1e-6;'
        '    end'
        'end'
        'tth  = sth / cth_safe;'
        'dphi = pr + sph * tth * qr + cph * tth * rr;'
        'dth  = cph * qr - sph * rr;'
        'dpsi = (sph / cth_safe) * qr + (cph / cth_safe) * rr;'
        ''
        'dp = (M_B(1) - qr * rr * (Iz - Iy)) / Ix;'
        'dq = (M_B(2) - rr * pr * (Ix - Iz)) / Iy;'
        'dr = (M_B(3) - pr * qr * (Iy - Ix)) / Iz;'
        ''
        'x_dot = [vx; vy; vz; dphi; dth; dpsi; acc(1); acc(2); acc(3); dp; dq; dr];'
        'end'
    }, newline), struct('x', '12', 'F_B', '3', 'M_B', '3', 'p_nl', '13', 'x_dot', '12'));

    add_block('simulink/Continuous/Integrator', [sub_path '/Int_State'], ...
        'InitialCondition', 'x0', 'Position', [770, 100, 800, 130]);

    %% 5. Wiring
    add_line(sub_path, 'u_in/1',                'Tricopter_Mixer/1');
    add_line(sub_path, 'Const_Params/1',        'Tricopter_Mixer/2');
    add_line(sub_path, 'Const_Params/1',        'Aero_Forces_Moments/3');
    add_line(sub_path, 'Const_Params/1',        'RigidBody_6DOF/4');

    add_line(sub_path, 'Tricopter_Mixer/1',     'Sum_Rotor/1');
    add_line(sub_path, 'Sum_Rotor/1',           'Gain_TauM/1');
    add_line(sub_path, 'Gain_TauM/1',           'Int_Rotors/1');
    add_line(sub_path, 'Int_Rotors/1',          'Sum_Rotor/2');
    add_line(sub_path, 'Int_Rotors/1',          'Aero_Forces_Moments/1');
    add_line(sub_path, 'Int_Rotors/1',          'w_rotors/1');

    add_line(sub_path, 'Tricopter_Mixer/2',     'Sum_Servo/1');
    add_line(sub_path, 'Sum_Servo/1',           'Gain_TauS/1');
    add_line(sub_path, 'Gain_TauS/1',           'Int_Servo/1');
    add_line(sub_path, 'Int_Servo/1',           'Sum_Servo/2');
    add_line(sub_path, 'Int_Servo/1',           'Aero_Forces_Moments/2');
    add_line(sub_path, 'Int_Servo/1',           'alpha_actual/1');

    add_line(sub_path, 'Aero_Forces_Moments/1', 'RigidBody_6DOF/2');
    add_line(sub_path, 'Aero_Forces_Moments/2', 'RigidBody_6DOF/3');
    add_line(sub_path, 'RigidBody_6DOF/1',      'Int_State/1');
    add_line(sub_path, 'Int_State/1',           'RigidBody_6DOF/1');
    add_line(sub_path, 'Int_State/1',           'x_true/1');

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
