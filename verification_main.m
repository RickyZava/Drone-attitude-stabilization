clear; clc; close all;
global Quad;

% Load constants and setup
run('drone_variables.m');  % make sure this sets Quad.Ts and Quad.t_plot correctly

% Define initial conditions grid (in radians)
phi_samples = linspace(deg2rad(-20), deg2rad(20), 10);
theta_samples = linspace(deg2rad(-20), deg2rad(20), 10);

% Verification thresholds
max_overshoot_deg = 15;   % maximum overshoot allowed (degrees)
settling_tol_deg = 2;     % settling tolerance ± degrees
settling_time_sec = 1;    % settling time threshold (seconds)

% Prepare results storage
results = struct();
idx = 1;

for i_phi = 1:length(phi_samples)
    for i_theta = 1:length(theta_samples)
        % Initialize Quad states
        Quad.phi = phi_samples(i_phi);
        Quad.theta = theta_samples(i_theta);
        Quad.psi = 0;
        
        Quad.phi_dot = 0;
        Quad.theta_dot = 0;
        Quad.psi_dot = 0;
        
        Quad.U1 = Quad.m * Quad.g;
        Quad.U2 = 0; Quad.U3 = 0; Quad.U4 = 0;
        
        % Reset PID controller internal states before simulation
        reset_pid_controller();
        
        % Select model type: nonlinear or linear
        use_nonlinear = true;
        
        % Run simulation
        [t, phi_traj, theta_traj] = run_simulation(Quad, use_nonlinear);
        
        % Convert radians to degrees for verification
        phi_deg = rad2deg(phi_traj);
        theta_deg = rad2deg(theta_traj);
        
        % Calculate overshoot (max absolute deviation from zero)
        overshoot_phi = max(abs(phi_deg));
        overshoot_theta = max(abs(theta_deg));
        
        % Check settling time
        settled_phi = check_settling_time(t, phi_deg, settling_tol_deg, settling_time_sec);
        settled_theta = check_settling_time(t, theta_deg, settling_tol_deg, settling_time_sec);
        
        % Store results
        results(idx).phi_init = rad2deg(phi_samples(i_phi));
        results(idx).theta_init = rad2deg(theta_samples(i_theta));
        results(idx).overshoot_phi = overshoot_phi;
        results(idx).overshoot_theta = overshoot_theta;
        results(idx).settled_phi = settled_phi;
        results(idx).settled_theta = settled_theta;
        results(idx).passed = (overshoot_phi <= max_overshoot_deg) && ...
                              (overshoot_theta <= max_overshoot_deg) && ...
                              settled_phi && settled_theta;
        idx = idx + 1;
    end
end

% Display summary
num_tests = length(results);
num_passed = sum([results.passed]);
fprintf('Verification Summary: %d/%d tests passed\n', num_passed, num_tests);
