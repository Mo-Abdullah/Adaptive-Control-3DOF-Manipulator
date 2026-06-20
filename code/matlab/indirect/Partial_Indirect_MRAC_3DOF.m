% Partial_Indirect_MRAC_3DOF
% Nonlinear partial indirect MRAC simulation for the voltage-driven 3-DOF
% manipulator. Adaptive torque compensation estimates structured uncertainty
% terms while a reference model defines the desired joint response.
%
% Run from the repository root:
%   run("code/matlab/indirect/Partial_Indirect_MRAC_3DOF.m")

% PART 1: Initialization and reference model setup
clear; clc; close all;

% Stable renderer settings reduce MATLAB figure warnings on some systems.
set(0,'DefaultFigureRenderer','opengl');
set(groot,'defaultAxesFontName','Times New Roman')
set(groot,'defaultTextFontName','Times New Roman')

set(groot,'defaultAxesFontSize',14)
set(groot,'defaultAxesFontWeight','bold')

set(groot,'defaultLineLineWidth',2.5)

set(groot,'defaultAxesGridAlpha',0.3)
set(groot,'defaultAxesXGrid','on')
set(groot,'defaultAxesYGrid','on')
% Simulation parameters
Ts = 0.001; T_end = 40; t = 0:Ts:T_end; N = length(t); n_joints = 3;

% Robot TRUE parameters
params.g = 9.81; params.Ra = 2.49; params.KA = 8.5;
params.Km = 0.0458; params.Kb = 0.0458; params.n = 65.5;
params.J1 = 0.0278; params.J2 = 0.0122; params.J3 = 0.0015;
params.Jeq = 0.053; params.Beq = 0.01;
params.m2 = 0.89; params.m3 = 0.25;
m_payload = 0;  % default payload mass
params.L2 = 0.1184; params.La = 0.24; params.L3 = 0.12;

C = params.Ra / (params.n * params.Km * params.KA);
motor_gain = (params.n * params.Km * params.KA / params.Ra);
friction = (params.Beq + params.n^2 * params.Km * params.Kb / params.Ra);
torque_to_voltage_gain = 1 / motor_gain;

q = zeros(3,N); dq = zeros(3,N); ddq = zeros(3,N);
u = zeros(3,N); tau = zeros(3,N); s = zeros(3,N);

n_params = [2, 4, 4];  % Joint 1: [fric, bias], Joints 2 & 3: [fric, grav, coul, bias]
theta_hat = cell(3,1); Gamma = cell(3,1); theta_hat_history = cell(3,1);
for i = 1:3
    theta_hat{i} = zeros(1, n_params(i));
    Gamma{i} = 0.5 * eye(n_params(i));
    theta_hat_history{i} = zeros(n_params(i), N);
end

Kp = diag([500 500 500]);
Kd = diag([300 300 300]);

% Smooth square-like reference commands for the three joints.
A1 = 0.4; f1 = 0.05;  % amplitude & frequency
r1 = A1 * tanh(8*sin(2*pi*f1*t));  % joint 1

% Joint 2: slower rise, smaller amp
A2 = 0.3; f2 = 0.035;
r2 = A2 * tanh(8*sin(2*pi*f2*t));  % joint 2

% Joint 3: very slow, small amp
A3 = 0.2; f3 = 0.025;
r3 = A3 * tanh(8*sin(2*pi*f3*t));  % joint 3

% Pack into r matrix
r = [r1; r2; r3];

% Reference model
Am = [0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1; -25 0 0 -10 0 0; 0 -25 0 0 -10 0; 0 0 -25 0 0 -10];
Bm = [0 0 0; 0 0 0; 0 0 0; 25 0 0; 0 25 0; 0 0 25];
Cm = [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0];
xm = zeros(6,N); ym = zeros(3,N); dym = zeros(3,N); ddym = zeros(3,N);
for k = 1:N-1
    xm_dot = Am * xm(:,k) + Bm * r(:,k);
    xm(:,k+1) = xm(:,k) + Ts * xm_dot;
    ym(:,k) = Cm * xm(:,k);
    dym(:,k) = xm(4:6,k);
end
for i = 1:3
    ddym(i,1:end-1) = diff(dym(i,:)) / Ts;
    ddym(i,end) = ddym(i,end-1);
end
% Additional utility for sign function
sign_dq = @(x) double(x > 0) - double(x < 0);

% PART 2: Main Control and Adaptation Loop
for k = 1:N-1
    % Tracking error and sliding surface
    e = ym(:,k) - q(:,k);
    de = dym(:,k) - dq(:,k);
    v = ddym(:,k) + Kd * de + Kp * e;
    s(:,k) = dq(:,k) - (dym(:,k) - Kp * e);

    % --- Simulate payload variation on Joint 3 ---
    if t(k) > 10 && t(k) < 30
        m_payload = 5.0;  % Payload added (kg)
    else
        m_payload = 0;
    end
    m3_total = params.m3 + m_payload;

    % --- Update inertia matrix ---
    q2 = q(2,k);
    q3 = q(3,k);
    dq_vec = dq(:,k);

    M11 = C*(params.J1 + params.Jeq + ...
             params.m2 * params.L2^2 * sin(q2)^2 + ...
             m3_total * params.La^2 * sin(q2)^2 + ...
             m3_total * params.L3^2 * sin(q3)^2 + ...
             2 * m3_total * params.La * params.L3 * sin(q2) * sin(q3));

    M22 = C*(params.J2 + params.Jeq + ...
             params.m2 * params.L2^2 + ...
             m3_total * params.La^2);

    M23 = C*(m3_total * params.L3 * params.La * cos(q2 - q3));

    M33 = C*(params.J3 + params.Jeq + m3_total * params.L3^2);

    M = [M11 0 0; 0 M22 M23; 0 M23 M33] + 1e-4 * eye(3);  % regularized

    % --- Update gravity vector ---
    d2 = -C * (params.m2 * params.g * params.L2 * sin(q2) + ...
               m3_total * params.g * params.La * sin(q2));

    d3 = -C * (m3_total * params.g * params.L3 * sin(q3));

    gravity = [0; d2; d3];
    F = friction * dq_vec;

    % Feedforward model torque (remove gravity to force adaptation)
    tau_model = M * v + F;

    % Adaptive torque
    tau_adaptive = zeros(3,1);
    for i = 1:3
        if i == 1
            Yi = [dq(i,k); 1];
        elseif i == 2
            Yi = [dq(i,k); sin(q2); sign_dq(dq(i,k)); 1];
        else
            Yi = [dq(i,k); sin(q3); sign_dq(dq(i,k)); 1];
        end
        tau_adaptive(i) = Yi' * theta_hat{i}';
    end

    % Total torque and control input
    tau(:,k) = tau_model + tau_adaptive;
    u(:,k) = torque_to_voltage_gain * tau(:,k);
    u(:,k) = max(min(u(:,k), 20), -20);

    % Plant dynamics
    applied_tau = motor_gain * u(:,k);
    ddq(:,k) = M \ (applied_tau - gravity - F);
    dq(:,k+1) = dq(:,k) + Ts * ddq(:,k);
    q(:,k+1) = q(:,k) + Ts * dq(:,k);

    % Adaptation law with sigma-modification
    sigma = 0.1;
    for i = 1:3
        if i == 1
            Yi = [dq(i,k); 1];
        elseif i == 2
            Yi = [dq(i,k); sin(q2); sign_dq(dq(i,k)); 1];
        else
            Yi = [dq(i,k); sin(q3); sign_dq(dq(i,k)); 1];
        end
        theta_dot = Gamma{i} * Yi * s(i,k) - sigma * theta_hat{i}';
        theta_hat{i} = theta_hat{i} + (theta_dot' * Ts);
        theta_hat_history{i}(:,k+1) = theta_hat{i}';
    end
end

% PART 3: Plotting Results

% Plot 1: Tracking performance
figure;
for i = 1:3
    subplot(3,1,i);
    h1 = plot(t, q(i,:), 'b', 'LineWidth', 1.5); hold on;
    h2 = plot(t, ym(i,:), 'r--', 'LineWidth', 1.5);
    ylabel(['q_', num2str(i), ' (rad)']);
    legend([h1 h2], {'Actual','Reference'}, 'AutoUpdate','off');
    title(['Joint ', num2str(i)]);
    grid on;
end
xlabel('Time (s)');
sgtitle('Tracking Performance');
drawnow;

% Plot 2: Control inputs
figure;
for i = 1:3
    subplot(3,1,i);
    plot(t, u(i,:), 'LineWidth', 1.5);
    ylabel(['u_', num2str(i), ' (V)']); grid on;
    title(['Control Input - Joint ', num2str(i)]);
end
xlabel('Time (s)');
sgtitle('Control Voltages');
drawnow;

% Plot 3: Sliding surfaces
figure;
for i = 1:3
    subplot(3,1,i);
    plot(t, s(i,:), 'LineWidth', 1.5);
    ylabel(['s_', num2str(i)]);
    title(['Sliding Surface - Joint ', num2str(i)]);
    grid on;
end
xlabel('Time (s)');
sgtitle('Sliding Surfaces');
drawnow;

% Plot 4: Parameter estimation
true_friction = friction;
true_bias = 0;
true_gravity2 = -C*(params.m2*params.g*params.L2 + params.m3*params.g*params.La);
true_gravity3 = -C*(params.m3*params.g*params.L3);
true_coulomb = 0;  % assume unmodeled

figure;
for i = 1:3
    % --- Friction subplot (always has 2 lines -> safe)
    subplot(3,4,4*(i-1)+1);
    hE = plot(t, theta_hat_history{i}(1,:), 'b', 'LineWidth', 1.5); hold on;
    hT = yline(true_friction, 'r--', 'LineWidth', 1.5);
    ylabel(['Joint ', num2str(i)]); title('Friction');
    legend([hE hT], {'Estimate','True'}, 'AutoUpdate','off'); grid on;

    % --- Gravity subplot (Joint 1 is N/A -> do NOT call legend)
    subplot(3,4,4*(i-1)+2);
    hold on; grid on; title('Gravity');

    if i == 2
        hE = plot(t, theta_hat_history{i}(2,:), 'b', 'LineWidth', 1.5);
        hT = yline(true_gravity2, 'r--', 'LineWidth', 1.5);
        legend([hE hT], {'Estimate','True'}, 'AutoUpdate','off');
    elseif i == 3
        hE = plot(t, theta_hat_history{i}(2,:), 'b', 'LineWidth', 1.5);
        hT = yline(true_gravity3, 'r--', 'LineWidth', 1.5);
        legend([hE hT], {'Estimate','True'}, 'AutoUpdate','off');
    else
        % N/A: avoid plotting NaN line and avoid legend call (this removes the warning)
        text(0.1,0.5,'N/A','Units','normalized','FontSize',10);
    end

    % --- Coulomb subplot (Joint 1 is N/A -> no legend)
    subplot(3,4,4*(i-1)+3);
    hold on; grid on;
    if i > 1
        idx = 3;
        hE = plot(t, theta_hat_history{i}(idx,:), 'b', 'LineWidth', 1.5);
        hT = yline(true_coulomb, 'r--', 'LineWidth', 1.5);
        title('Coulomb Friction');
        legend([hE hT], {'Estimate','True'}, 'AutoUpdate','off');
    else
        title('Coulomb (N/A)');
        text(0.1,0.5,'N/A','Units','normalized','FontSize',10);
    end

    % --- Bias subplot (always has 2 lines -> safe)
    subplot(3,4,4*(i-1)+4);
    bias_idx = n_params(i);
    hE = plot(t, theta_hat_history{i}(bias_idx,:), 'b', 'LineWidth', 1.5); hold on;
    hT = yline(true_bias, 'r--', 'LineWidth', 1.5);
    title('Bias');
    legend([hE hT], {'Estimate','True'}, 'AutoUpdate','off'); grid on;
end

sgtitle('Parameter Estimates: Friction, Gravity, Coulomb, Bias');
drawnow;
