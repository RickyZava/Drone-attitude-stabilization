% This the main script that has to be run 
clear; clc;
close all;
global Quad;

init_plot;
plot_quad_model;

%% This the simulation of the linear dynamics
run('drone_variables.m');  %
Quad.phi_dot = 0; 
Quad.theta_dot = 0; 
Quad.psi_dot = 0;
Quad.phi = deg2rad(-10 + (20)*rand());      % Initial phi value (roll, radians)
Quad.theta = deg2rad(-10 + (20)*rand());    % Initial theta value (pitch, radians)
Quad.psi = deg2rad(-10 + (20)*rand());  
Quad_phi_init = Quad.phi;
Quad_theta_init = Quad.theta; % Store the same initial condition also for the non linear model
Quad_psi_init = Quad.psi;

% Set constant control input
Quad.U1 = Quad.m * Quad.g;
Quad.U2 = 0;    % No torques
Quad.U3 = 0;
Quad.U4 = 0;

% Prepare storage vectors
num_steps = length(Quad.t_plot);
U1_vec = zeros(1, num_steps);
U2_vec = zeros(1, num_steps);
U3_vec = zeros(1, num_steps);
U4_vec = zeros(1, num_steps);

Z_vec = zeros(1, num_steps);
X_vec = zeros(1, num_steps);
Y_vec = zeros(1, num_steps);
phi_vec = zeros(1, num_steps);
theta_vec = zeros(1, num_steps);
psi_vec = zeros(1, num_steps);

% Disturbance parameters
k_step_phi = 300;               % Center time step for phi disturbance
phi_disturbance = deg2rad(5);  % Peak disturbance magnitude for phi (radians)
disturbance_width_phi = 50;      % Width (spread) of Gaussian disturbance for phi

k_step_theta = 500;              % Center time step for theta disturbance
theta_disturbance = deg2rad(10); % Peak disturbance magnitude for theta (radians)
disturbance_width_theta = 50;     % Width (spread) of Gaussian disturbance for theta

for k = 1:num_steps
    % Run dynamics and control
    drone_dynamics_linear();  
    sensor_meas;
    control;
    
    % Apply Gaussian disturbance to phi (roll)
    phi_disturbance_current = phi_disturbance * exp(-((k - k_step_phi)^2) / (2 * disturbance_width_phi^2));
    Quad.phi = Quad.phi + phi_disturbance_current;
    
    % Apply Gaussian disturbance to theta (pitch)
    theta_disturbance_current = theta_disturbance * exp(-((k - k_step_theta)^2) / (2 * disturbance_width_theta^2));
   Quad.theta = Quad.theta + theta_disturbance_current;
    
    % Store input data
    U1_vec(k) = Quad.U1;  
    U2_vec(k) = Quad.U2;  
    U3_vec(k) = Quad.U3;  
    U4_vec(k) = Quad.U4;  
    
    % Store position data 
    Z_vec(k) = Quad.Z;
    X_vec(k) = Quad.X;
    Y_vec(k) = Quad.Y;
    phi_vec(k) = Quad.phi;
    theta_vec(k) = Quad.theta;
    psi_vec(k) = Quad.psi;

    % Plot the Quadrotor's Position
    if mod(Quad.counter, 3) == 0
        plot_quad;
        drawnow;
    end

    Quad.init = 1;
end

%% 

% Plot results
figure;

subplot(3,2,1);
plot(Quad.t_plot, -Z_vec, 'b', 'LineWidth', 1.5);
 
xlabel('Time (s)'); ylabel('Z (m)'); title('Altitude (Z)'); grid on;

Quad.theta =0.5 ;    % Initial theta value (rotation about Y GF, pitch, radians)
subplot(3,2,2);
plot(Quad.t_plot, X_vec, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('X (m)'); title('Position X'); grid on;

subplot(3,2,3);
plot(Quad.t_plot, Y_vec, 'g', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Y (m)'); title('Position Y'); grid on;

subplot(3,2,4);
plot(Quad.t_plot, rad2deg(phi_vec), 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\phi (deg)'); title('Roll (\phi)'); grid on;

subplot(3,2,5);
plot(Quad.t_plot, rad2deg(theta_vec), 'm', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\theta (deg)'); title('Pitch (\theta)'); grid on;

subplot(3,2,6);
plot(Quad.t_plot, rad2deg(psi_vec), 'c', 'LineWidth', 1.5);

xlabel('Time (s)'); ylabel('\psi (deg)'); title('Yaw (\psi)'); grid on;

sgtitle('Linear Dynamic model');  % Overall title for the figure



% Plot input data
figure;

subplot(3,2,1);
plot(Quad.t_plot, U1_vec, 'b', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U1 (N)'); title('Input U1 Thrust'); grid on;

subplot(3,2,2);
plot(Quad.t_plot,U2_vec, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U2 (N)'); title('Input U2 roll'); grid on;

subplot(3,2,3);
plot(Quad.t_plot, U3_vec, 'g', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U3 (N)'); title('Input U3 pitch'); grid on;

subplot(3,2,4);
plot(Quad.t_plot, U4_vec, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U4 (N)'); title('Input U4 yaw'); grid on;


sgtitle('Input data');  % Overall title for the figure




 
%Plot the 3d space trajectory 
figure; % Open new figure window
plot3(X_vec, Y_vec, Z_vec, 'LineWidth', 2);
grid on;
xlabel('X');
ylabel('Y');
zlabel('Z');
title('3D Trajectory linear model');
axis equal; % To keep the scale same on all axes



%-----------------------------------------
% 
% 
%now the non linear model                 -
% 
% 
% ----------------------------------------



% Generate disturbance shape vectors for visualization
phi_disturbance_profile = phi_disturbance * exp(-(((1:num_steps) - k_step_phi).^2) / (2 * disturbance_width_phi^2));
theta_disturbance_profile = theta_disturbance * exp(-(((1:num_steps) - k_step_theta).^2) / (2 * disturbance_width_theta^2));

% Plot disturbance profiles
figure;
plot(1:num_steps, rad2deg(phi_disturbance_profile), 'b-', 'LineWidth', 2);
hold on;
plot(1:num_steps, rad2deg(theta_disturbance_profile), 'r--', 'LineWidth', 2);
xlabel('Time Step');
ylabel('Disturbance Angle (degrees)');
title('Gaussian Disturbance Profiles for Roll (phi) and Pitch (theta)');
legend('Roll (phi) disturbance', 'Pitch (theta) disturbance');
grid on;





%% Simulating now the non linear model

run('drone_variables.m');  %
Quad.phi_dot = 0; 
Quad.theta_dot = 0; 
 Quad.psi_dot = 0;

Quad.phi=0;
Quad.theta=0;
Quad.psi=0;

% Set constant control input
Quad.U1 = Quad.m * Quad.g;
Quad.U2 = 0;    % No torques
Quad.U3 = 0;
Quad.U4 = 0;

% Prepare storage vectors
num_steps = length(Quad.t_plot);
U1_vec = zeros(1, num_steps);
U2_vec = zeros(1, num_steps);
U3_vec = zeros(1, num_steps);
U4_vec = zeros(1, num_steps);

Z_vec = zeros(1, num_steps);
X_vec = zeros(1, num_steps);
Y_vec = zeros(1, num_steps);
phi_vec = zeros(1, num_steps);
theta_vec = zeros(1, num_steps);
psi_vec = zeros(1, num_steps);

% Disturbance parameters
k_step_phi = 300;               % Center time step for phi disturbance
phi_disturbance = deg2rad(5);  % Peak disturbance magnitude for phi (radians)
disturbance_width_phi = 50;      % Width (spread) of Gaussian disturbance for phi

k_step_theta = 500;              % Center time step for theta disturbance
theta_disturbance = deg2rad(10); % Peak disturbance magnitude for theta (radians)
disturbance_width_theta = 50;     % Width (spread) of Gaussian disturbance for theta

for k = 1:num_steps
    % Run dynamics and control
    drone_dynamics();  
    sensor_meas;
    control;
    
    % Apply Gaussian disturbance to phi (roll)
    phi_disturbance_current = phi_disturbance * exp(-((k - k_step_phi)^2) / (2 * disturbance_width_phi^2));
    Quad.phi = Quad.phi + phi_disturbance_current;
    
    % Apply Gaussian disturbance to theta (pitch)
  % theta_disturbance_current = theta_disturbance * exp(-((k - k_step_theta)^2) / (2 * disturbance_width_theta^2));
   %Quad.theta = Quad.theta + theta_disturbance_current;
    
    % Store input data
    U1_vec(k) = Quad.U1;  
    U2_vec(k) = Quad.U2;  
    U3_vec(k) = Quad.U3;  
    U4_vec(k) = Quad.U4;  
    
    % Store position data 
    Z_vec(k) = Quad.Z;
    X_vec(k) = Quad.X;
    Y_vec(k) = Quad.Y;
    phi_vec(k) = Quad.phi;
    theta_vec(k) = Quad.theta;
    psi_vec(k) = Quad.psi;

    % Plot the Quadrotor's Position
    if mod(Quad.counter, 3) == 0
        plot_quad;
        drawnow;
    end

    Quad.init = 1;
end
%% 

% Plot results
figure;

subplot(3,2,1);
plot(Quad.t_plot, Z_vec, 'b', 'LineWidth', 1.5);
 
xlabel('Time (s)'); ylabel('Z (m)'); title('Altitude (Z)'); grid on;

Quad.theta =0.5 ;    % Initial theta value (rotation about Y GF, pitch, radians)
subplot(3,2,2);
plot(Quad.t_plot, X_vec, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('X (m)'); title('Position X'); grid on;

subplot(3,2,3);
plot(Quad.t_plot, Y_vec, 'g', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Y (m)'); title('Position Y'); grid on;

subplot(3,2,4);
plot(Quad.t_plot, rad2deg(phi_vec), 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\phi (deg)'); title('Roll (\phi)'); grid on;

subplot(3,2,5);
plot(Quad.t_plot, rad2deg(theta_vec), 'm', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\theta (deg)'); title('Pitch (\theta)'); grid on;

subplot(3,2,6);
plot(Quad.t_plot, rad2deg(psi_vec), 'c', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\psi (deg)'); title('Yaw (\psi)'); grid on;

sgtitle('Non Linear Dynamic model');  % Overall title for the figure



% Plot input data
figure;

subplot(3,2,1);
plot(Quad.t_plot, U1_vec, 'b', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U1 (N)'); title('Input U1 Thrust'); grid on;

subplot(3,2,2);
plot(Quad.t_plot,U2_vec, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U2 (N)'); title('Input U2 roll'); grid on;

subplot(3,2,3);
plot(Quad.t_plot, U3_vec, 'g', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U3 (N)'); title('Input U3 pitch'); grid on;

subplot(3,2,4);
plot(Quad.t_plot, U4_vec, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('U4 (N)'); title('Input U4 yaw'); grid on;


sgtitle('Input data');  % Overall title for the figure



figure; % Open new figure window
plot3(X_vec, Y_vec, Z_vec, 'LineWidth', 2);
grid on;
xlabel('X');
ylabel('Y');
zlabel('Z');
title('3D Trajectory non linear model');
axis equal; % To keep the scale same on all axes
