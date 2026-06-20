% Ideal_Controller_Design_MRAC
% Computes the ideal matching gains used as a reference for the direct
% linearized MIMO MRAC simulation.
%
% Run from the repository root:
%   run("code/matlab/direct/Ideal_Controller_Design_MRAC.m")

clc; clear; close all;

% Reference model used by the direct MRAC script.
Am = [0 0 0 1 0 0;
      0 0 0 0 1 0;
      0 0 0 0 0 1;
     -25 0 0 -10 0 0;
      0 -25 0 0 -10 0;
      0 0 -25 0 0 -10];

Bm = [0 0 0;
      0 0 0;
      0 0 0;
     25 0 0;
      0 25 0;
      0 0 25];

% Linearized 3-DOF manipulator plant.
Ap = [
     0         0         0    1.0000         0         0;
     0         0         0         0    1.0000         0;
     0         0         0         0         0    1.0000;
     0         0         0 -459.3346         0         0;
     0   17.7919   -0.4000         0 -407.0246   50.4402;
     0   -2.2048    5.1150         0   50.4402 -645.0500
];

Bp = [
     0         0         0;
     0         0         0;
     0         0         0;
 126.7404         0         0;
     0  112.3069  -13.9176;
     0  -13.9176  177.9833
];

% Ideal matching gains: Ap + Bp*G = Am and Bp*Ku = Bm.
G = pinv(Bp) * (Am - Ap);  % State/reference-model gain block.
Ku = pinv(Bp) * Bm;        % Reference-input gain block.
Ke = zeros(3, 3);          % No filtered-error gain in exact matching.

Kr_star = [Ke, G, Ku];     % Full 3 x 12 ideal gain matrix.

disp('Ideal MRAC Gain Matrix K_r^* (size 3x12):');
disp(Kr_star);

disp('--- Components ---');
disp('Ke block (error gain):'); disp(Ke);
disp('Kx block (reference state gain):'); disp(G);
disp('Ku block (reference input gain):'); disp(Ku);
