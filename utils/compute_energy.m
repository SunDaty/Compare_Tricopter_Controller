function energy = compute_energy(sim_data, p)
% COMPUTE_ENERGY Compute mechanical & electrical propulsion energy for a Tricopter simulation.
%
% Physics model synchronized with Report Section 6.2 & add_tricopter_6dof_plant.m:
%   - Rotor aerodynamic shaft power: P_mech(t) = sum_{i=1..3} kM * w_i(t)^3  [W]
%   - Tail servo electrical power:   P_servo(t) = P_idle + (0.15*|alpha_dot| + 0.05*alpha_dot^2)/eta_servo
%   - Total electrical power (3S LiPo, eta_drive = 0.80):
%       P_elec(t) = P_mech(t) / eta_drive + P_servo(t)  [W]
%   - Excess energy vs static hover: dE = E - P_hover * T_dur  [J]

    if nargin < 2 || isempty(p)
        p = tricopter_params();
    end

    t     = sim_data.t(:);
    n_t   = numel(t);
    T_dur = max(1e-6, t(end) - t(1));

    if isfield(sim_data, 'w_rotors') && ~isempty(sim_data.w_rotors)
        w_rotors = sim_data.w_rotors;
    else
        w_rotors = repmat(p.w_hover, n_t, 3);
    end

    if isfield(sim_data, 'alpha_actual') && ~isempty(sim_data.alpha_actual)
        alpha_act = sim_data.alpha_actual(:);
    elseif isfield(sim_data, 'u_sat') && ~isempty(sim_data.u_sat)
        alpha_act = p.alpha_trim + sim_data.u_sat(:, 4);
    else
        alpha_act = repmat(p.alpha_trim, n_t, 1);
    end

    %% Instantaneous Power Curves
    P_rotors_mech = p.kM * (w_rotors .^ 3);         % Nx3 [W]
    P_mech        = sum(P_rotors_mech, 2);          % Nx1 [W]

    alpha_dot = gradient(alpha_act, t);             % [rad/s]
    P_servo   = p.P_servo_idle + (1.0 / p.eta_servo) * ...
                (0.15 * abs(alpha_dot) + 0.05 * (alpha_dot .^ 2));
    P_elec    = P_mech / p.eta_drive + P_servo;     % Nx1 [W]

    %% Cumulative & Total Energy
    E_mech_cum_J = cumtrapz(t, P_mech);
    E_elec_cum_J = cumtrapz(t, P_elec);

    E_mech_J  = E_mech_cum_J(end);
    E_elec_J  = E_elec_cum_J(end);
    E_servo_J = trapz(t, P_servo);

    E_elec_Wh  = E_elec_J / 3600.0;
    E_elec_mAh = (E_elec_Wh / p.V_batt) * 1000.0;

    E_hover_mech_J = p.P_hover_mech * T_dur;
    E_hover_elec_J = p.P_hover_elec * T_dur;

    dE_mech_J   = E_mech_J - E_hover_mech_J;
    dE_elec_J   = E_elec_J - E_hover_elec_J;
    dE_elec_pct = 100.0 * dE_elec_J / max(1e-6, E_hover_elec_J);

    P_avg_W  = E_elec_J / T_dur;
    P_peak_W = max(P_elec);
    P_std_W  = std(P_elec);

    E_batt_usable_Wh = p.V_batt * (p.C_batt_mAh * 1e-3) * p.batt_usable_frac;
    est_flight_min   = (E_batt_usable_Wh / max(1e-6, P_avg_W)) * 60.0;

    %% Mathematical Control Effort
    if isfield(sim_data, 'u_sat') && ~isempty(sim_data.u_sat)
        J_u   = trapz(t, sum(sim_data.u_sat .^ 2, 2));
        u_rms = sqrt(mean(sim_data.u_sat .^ 2, 1));
    else
        J_u   = 0;
        u_rms = zeros(1, 4);
    end

    %% Populate Output Struct
    energy.t              = t;
    energy.T_dur_s        = T_dur;
    energy.P_rotors_mech  = P_rotors_mech;
    energy.P_mech         = P_mech;
    energy.P_servo        = P_servo;
    energy.P_elec         = P_elec;
    energy.E_mech_cum_J   = E_mech_cum_J;
    energy.E_elec_cum_J   = E_elec_cum_J;
    energy.E_mech_J       = E_mech_J;
    energy.E_elec_J       = E_elec_J;
    energy.E_servo_J      = E_servo_J;
    energy.E_elec_Wh      = E_elec_Wh;
    energy.E_elec_mAh     = E_elec_mAh;
    energy.E_hover_mech_J = E_hover_mech_J;
    energy.E_hover_elec_J = E_hover_elec_J;
    energy.dE_mech_J      = dE_mech_J;
    energy.dE_elec_J      = dE_elec_J;
    energy.dE_elec_pct    = dE_elec_pct;
    energy.P_avg_W        = P_avg_W;
    energy.P_peak_W       = P_peak_W;
    energy.P_std_W        = P_std_W;
    energy.est_flight_min = est_flight_min;
    energy.J_u            = J_u;
    energy.u_rms          = u_rms;
end
