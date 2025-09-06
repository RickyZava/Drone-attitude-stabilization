function [t_plot, phi_traj, theta_traj] = run_simulation(Quad, use_nonlinear)
    global Quad;
    
    num_steps = length(Quad.t_plot);
    phi_vec = zeros(1, num_steps);
    theta_vec = zeros(1, num_steps);
    
    % Reset simulation counter and init flag
    Quad.counter = 0; 
    Quad.init = 0;
    
    for k = 1:num_steps
        Quad.counter = Quad.counter + 1;
        
        % Run dynamics and control
        if use_nonlinear
            drone_dynamics();  
        else
            drone_dynamics_linear();  
        end
        
        sensor_meas;
        control;
        
        % Store Euler angles
        phi_vec(k) = Quad.phi;
        theta_vec(k) = Quad.theta;
    end
    
    t_plot = Quad.t_plot;
    phi_traj = phi_vec;
    theta_traj = theta_vec;
end
