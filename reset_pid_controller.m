function reset_pid_controller()
    global Quad;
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
