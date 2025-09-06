function control
    % Access global Quad structure
    global Quad;

    % Desired angles (hover condition)
    phi_des   = 0;   % Roll
    theta_des = 0;   % Pitch
    psi_des   = 0;   % Yaw

    %% PID Gains
    Kp_phi = 0.738935448445588;   Ki_phi = 0.252921119743062;  Kd_phi = 0.496408272068029;
    Kp_theta =0.738935448445588; Ki_theta = 0.252921119743062; Kd_theta = 0.496408272068029;
    Kp_psi = 0.92072816098569;   Ki_psi =0.0622026574458818;  Kd_psi = 2.39814132949295;

    %% Low-pass filter coefficient for derivative terms
    alpha = 0.9;  % closer to 1 = more filtering

    %% Initialize integrators, previous errors, and filtered derivatives
    if ~isfield(Quad, 'phi_error_int')
        Quad.phi_error_int = 0;
        Quad.theta_error_int = 0;
        Quad.psi_error_int = 0;

        Quad.phi_error_prev = 0;
        Quad.theta_error_prev = 0;
        Quad.psi_error_prev = 0;

        Quad.d_phi_filt = 0;
        Quad.d_theta_filt = 0;
        Quad.d_psi_filt = 0;
    end

    %% Compute errors
    error_phi   = phi_des   - Quad.phi;
    error_theta = theta_des - Quad.theta;
    error_psi   = psi_des   - Quad.psi;

    %% Integrate error
    Quad.phi_error_int   = Quad.phi_error_int   + error_phi   * Quad.Ts;
    Quad.theta_error_int = Quad.theta_error_int + error_theta * Quad.Ts;
    Quad.psi_error_int   = Quad.psi_error_int   + error_psi   * Quad.Ts;

    %% Raw Derivatives
    d_phi_raw   = (error_phi   - Quad.phi_error_prev)   / Quad.Ts;
    d_theta_raw = (error_theta - Quad.theta_error_prev) / Quad.Ts;
    d_psi_raw   = (error_psi   - Quad.psi_error_prev)   / Quad.Ts;

    %% Apply Low-Pass Filter to Derivatives
    Quad.d_phi_filt   = alpha * Quad.d_phi_filt   + (1 - alpha) * d_phi_raw;
    Quad.d_theta_filt = alpha * Quad.d_theta_filt + (1 - alpha) * d_theta_raw;
    Quad.d_psi_filt   = alpha * Quad.d_psi_filt   + (1 - alpha) * d_psi_raw;

    %% PID Output → Torques U2, U3, U4
    Quad.U2 = Kp_phi   * error_phi   + Ki_phi   * Quad.phi_error_int   + Kd_phi   * Quad.d_phi_filt;
    if abs(Quad.U2) >= Quad.U2_max
        Quad.U2 = sign(Quad.U2) * Quad.U2_max;
    end

    Quad.U3 = Kp_theta * error_theta + Ki_theta * Quad.theta_error_int + Kd_theta * Quad.d_theta_filt;
    if abs(Quad.U3) >= Quad.U3_max
        Quad.U3 = sign(Quad.U3) * Quad.U3_max;
    end

    Quad.U4 = Kp_psi   * error_psi   + Ki_psi   * Quad.psi_error_int   + Kd_psi   * Quad.d_psi_filt;
    if abs(Quad.U4) >= Quad.U4_max
        Quad.U4 = sign(Quad.U4) * Quad.U4_max;
    end

    %% Save previous errors
    Quad.phi_error_prev = error_phi;
    Quad.theta_error_prev = error_theta;
    Quad.psi_error_prev = error_psi;
end
