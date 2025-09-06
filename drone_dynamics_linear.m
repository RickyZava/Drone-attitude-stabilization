% Wil Selby
% Washington, DC
function drone_dynamics_linear
global Quad;

%% Update Accelerations (Linear Model)

% Translational accelerations
Quad.X_ddot = (-Quad.theta * Quad.U1) / Quad.m;
Quad.Y_ddot = ( Quad.phi   * Quad.U1) / Quad.m;
Quad.Z_ddot = (-Quad.U1) / Quad.m + Quad.g;

% Rotational accelerations (angular accelerations)
Quad.phi_ddot   = Quad.U2 / Quad.Jx;
Quad.theta_ddot = Quad.U3 / Quad.Jy;
Quad.psi_ddot   = Quad.U4 / Quad.Jz;

% Angular velocities (p, q, r) are derivatives of Euler angles (small angle approx)
Quad.phi_dot   = Quad.p;
Quad.theta_dot = Quad.q;
Quad.psi_dot   = Quad.r;

%% Disturbance model (if any)
Quad.X_ddot = Quad.X_ddot + Quad.X_dis / Quad.m;
Quad.Y_ddot = Quad.Y_ddot + Quad.Y_dis / Quad.m;
Quad.Z_ddot = Quad.Z_ddot + Quad.Z_dis / Quad.m;

Quad.phi_dot   = Quad.phi_dot   + Quad.phi_dis   / Quad.Jx * Quad.Ts;
Quad.theta_dot = Quad.theta_dot + Quad.theta_dis / Quad.Jy * Quad.Ts;
Quad.psi_dot   = Quad.psi_dot   + Quad.psi_dis   / Quad.Jz * Quad.Ts;

%% Update Velocities and Positions (Euler Integration)

% Translational velocities and positions
Quad.X_dot = Quad.X_dot + Quad.X_ddot * Quad.Ts;
Quad.X     = Quad.X     + Quad.X_dot * Quad.Ts;

Quad.Y_dot = Quad.Y_dot + Quad.Y_ddot * Quad.Ts;
Quad.Y     = Quad.Y     + Quad.Y_dot * Quad.Ts;

Quad.Z_dot = Quad.Z_dot + Quad.Z_ddot * Quad.Ts;
Quad.Z     = Quad.Z     + Quad.Z_dot * Quad.Ts;

% Angular accelerations to angular velocities
Quad.p = Quad.p + Quad.phi_ddot * Quad.Ts;
Quad.q = Quad.q + Quad.theta_ddot * Quad.Ts;
Quad.r = Quad.r + Quad.psi_ddot * Quad.Ts;

% Angular velocities to angles
Quad.phi   = Quad.phi   + Quad.phi_dot * Quad.Ts;
Quad.theta = Quad.theta + Quad.theta_dot * Quad.Ts;
Quad.psi   = Quad.psi   + Quad.psi_dot * Quad.Ts;

%% Update Plotting Variables

Quad.Z_plot(Quad.counter) = -Quad.Z;
Quad.Z_ref_plot(Quad.counter) = -Quad.Z_des;

Quad.X_plot(Quad.counter) = Quad.X;
Quad.X_ref_plot(Quad.counter) = Quad.X_des;

Quad.Y_plot(Quad.counter) = Quad.Y;
Quad.Y_ref_plot(Quad.counter) = Quad.Y_des;

Quad.phi_plot(Quad.counter) = Quad.phi;
Quad.phi_ref_plot(Quad.counter) = Quad.phi_des;

Quad.theta_plot(Quad.counter) = Quad.theta;
Quad.theta_ref_plot(Quad.counter) = Quad.theta_des;

Quad.psi_plot(Quad.counter) = Quad.psi;
Quad.psi_ref_plot(Quad.counter) = Quad.psi_des;

Quad.counter = Quad.counter + 1;

end
