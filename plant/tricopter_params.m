% TRICOPTER_PARAMS 
function p = tricopter_params()
    %% Discrete Timing & Simulation Defaults
    p.ts    = 0.01;     % Controller & estimator sample period [s] (100 Hz)
    p.T_sim = 10.0;     % Default simulation horizon [s]
    
    %% Physical Constants & Rigid-Body Inertia
    p.g  = 9.81;        % Gravity
    p.m  = 1.5;         % mass
    p.Ix = 0.018137;    % RPY moment of inertia 
    p.Iy = 0.018137;    
    p.Iz = 0.036274;    
    p.L  = 0.29;        % Moment arm from CG to rotor axes

    %% Hover Trim & Rotor Aerodynamic Coefficients
    p.F_hover      = p.m * p.g;         % Total hover thrust 
    p.F_hover_tail = p.F_hover / 3;     % Tail rotor hover thrust 
    p.kF           = 1.3e-5;            % Rotor thrust coefficient [N/(rad/s)^2]
    p.kM           = 1.56e-7;           % Rotor drag torque coefficient [N*m/(rad/s)^2]

    %% 6-DOF Rotor & Servo Actuator Parameters
    p.w_min      = 100;                             %  rotor speed 
    p.w_max      = 880;                             
    p.w_hover    = sqrt(p.F_hover_tail / p.kF);     % Hover rotor speed 
    p.alpha_trim = atan(p.kM / (p.L * p.kF));       % Hover tail tilt
    p.tau_motor  = 0.025;                           % BLDC + ESC 
    p.tau_servo  = 0.030;                           % Tail servo 

    %% Actuator Perturbation Limits Around Hover: u = [dT; Mx; My; alpha]
    p.alpha_max = deg2rad(30);          
    p.u_min     = [-p.F_hover; -1.5; -1.5; -p.alpha_max];
    p.u_max     = [ 15.0;       1.5;  1.5;  p.alpha_max];

    %% Packed Parameter Vector for 6-DOF MATLAB Function Blocks
    p.nl_vec = [p.m; p.g; p.Ix; p.Iy; p.Iz; p.L; p.kF; p.kM; ...
                p.F_hover; p.alpha_trim; p.alpha_max; p.w_min; p.w_max];

    %% Sensor Noise 1-Sigma Standard Deviations (12 independent channels)
    % Order: [x y z (m), phi theta psi (rad), vx vy vz (m/s), p q r (rad/s)]
    p.sig_meas = [0.05 0.05 0.05  0.0087 0.0087 0.0262  0.05 0.05 0.05  0.02 0.02 0.02];

    %% Rotor & Propulsion Efficiency / Battery Parameters (Report Section 6.2)
    p.eta_drive        = 0.80;      % BLDC + ESC drive efficiency (Section 6.2.1)
    p.V_batt           = 11.1;      % LiPo 3S nominal voltage [V]
    p.C_batt_mAh       = 5000;      % LiPo 3S capacity [mAh]
    p.batt_usable_frac = 0.80;      % 80% DoD usable battery fraction
    p.P_servo_idle     = 0.5;       % Tail servo holding/idle electrical power [W]
    p.eta_servo        = 0.65;      % Tail servo electromechanical efficiency
    p.P_hover_mech     = 3 * p.kM * (p.w_hover^3);                        % Hover shaft power [W]
    p.P_hover_elec     = p.P_hover_mech / p.eta_drive + p.P_servo_idle;   % Hover electrical power [W]

    %% Metadata
    p.state_names = {'x','y','z','phi','theta','psi','vx','vy','vz','p','q','r'};
    p.input_names = {'dT','Mx','My','alpha'};
end
