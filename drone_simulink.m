% Given A, B matrices from before
global quad;
clc;
clear all;
run('drone_variables.m'); 
Jx = Quad.Jx; Jy = Quad.Jy; Jz = Quad.Jz; % example values

A = [0 0 0 1 0 0;
     0 0 0 0 1 0;
     0 0 0 0 0 1;
     0 0 0 0 0 0;
     0 0 0 0 0 0;
     0 0 0 0 0 0];
B = [0     0       0;
     0     0       0;
     0     0       0;
     1/Jx 0      0;
     0    1/Jy   0;
    0     0       1/Jz];

C = eye(6);
D = zeros(6,3);

% Create state-space system
sys = ss(A,B,C,D);

% Calculate transfer function matrix
G = tf(sys);
isstable(sys);