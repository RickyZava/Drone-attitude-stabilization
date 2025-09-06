function loss = disturbance_objective(x)
    global Quad;
    
    num_steps = length(Quad.t_plot);
    
    % Create zero disturbance signal vector
    theta_disturbance_signal = zeros(1, num_steps);
    
    % Fixed impulse time steps (adjust as needed)
    disturbance_steps = [100, 200, 300, 400, 500];
    
    % Apply impulses from optimization variables (input x is a table)
    theta_disturbance_signal(disturbance_steps(1)) = x.d1;
    theta_disturbance_signal(disturbance_steps(2)) = x.d2;
    theta_disturbance_signal(disturbance_steps(3)) = x.d3;
    theta_disturbance_signal(disturbance_steps(4)) = x.d4;
    theta_disturbance_signal(disturbance_steps(5)) = x.d5;
    
    % Reset quadrotor states & PID integrators before simulation
    reset_quad_states_and_integrators();
    
    phi_vec = zeros(1, num_steps);
    theta_vec = zeros(1, num_steps);
    
    for k = 1:num_steps
        drone_dynamics_linear();
        sensor_meas();
        control();
        
        % Add disturbance impulse to pitch angle
        Quad.theta = Quad.theta + theta_disturbance_signal(k);
        
        % Store angles
        phi_vec(k) = Quad.phi;
        theta_vec(k) = Quad.theta;
    end
    
    % Max absolute angle reached (roll or pitch)
    max_angle = max(max(abs(phi_vec)), max(abs(theta_vec)));
    
    % Objective is negative max angle (maximize angle)
    loss = -max_angle;
end


function reset_quad_states_and_integrators()
    global Quad;
    % Reset initial angles and rates (same logic as your original init)
    Quad.phi = deg2rad(-10 + (20)*rand());
    Quad.theta = deg2rad(-10 + (20)*rand());
    Quad.psi = deg2rad(-10 + (20)*rand());
    Quad.phi_dot = 0; 
    Quad.theta_dot = 0; 
    Quad.psi_dot = 0;
    
    % Reset PID states
    Quad.phi_error_int = 0;
    Quad.theta_error_int = 0;
    Quad.psi_error_int = 0;
    
    Quad.phi_error_prev = 0;
    Quad.theta_error_prev = 0;
    Quad.psi_error_prev = 0;
    
    Quad.d_phi_filt = 0;
    Quad.d_theta_filt = 0;
    Quad.d_psi_filt = 0;
    
    Quad.init = 0;
    
    % Reset inputs (hover thrust, zero torque)
    Quad.U1 = Quad.m * Quad.g;
    Quad.U2 = 0;
    Quad.U3 = 0;
    Quad.U4 = 0;
end
