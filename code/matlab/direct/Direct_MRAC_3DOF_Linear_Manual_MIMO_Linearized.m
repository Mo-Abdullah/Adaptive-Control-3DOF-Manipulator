% Direct_MRAC_3DOF_Linear_Manual_MIMO_Linearized
% Direct MIMO MRAC simulation for the linearized voltage-driven 3-DOF
% manipulator. The ASPR filter forms the augmented tracking error used for
% adaptation.
%
% Run from the repository root:
%   run("code/matlab/direct/Direct_MRAC_3DOF_Linear_Manual_MIMO_Linearized.m")

% PART 1: Initialization and reference model setup
clear; clc; close all;

% Simulation parameters
Ts = 0.001;              % Sampling time [s]
T_end = 40;              % Total simulation time [s]
t = 0:Ts:T_end;          % Time vector
N = length(t);           % Number of steps
n_joints = 3;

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



% Reference model (same structure as plant: 6 states, 3 inputs)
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
Cm = [1 0 0 0 0 0;
      0 1 0 0 0 0;
      0 0 1 0 0 0];

% Initialize plant states
xp = zeros(6, N);   % State: [q1 q2 q3 dq1 dq2 dq3]
yp = zeros(3, N);   % Output: [q1 q2 q3]

% Initialize reference model states
xm = zeros(6, N);
ym = zeros(3, N);  % output
dym = zeros(3, N); % velocity
ddym = zeros(3, N);% acceleration

% Simulate reference model
for k = 1:N-1
    xm_dot = Am * xm(:,k) + Bm * r(:,k);
    xm(:,k+1) = xm(:,k) + Ts * xm_dot;
    ym(:,k) = Cm * xm(:,k);
    dym(:,k) = xm(4:6,k);
end

% Compute acceleration (ddym)
for i = 1:3
    ddym(i,1:end-1) = diff(dym(i,:)) / Ts;
    ddym(i,end) = ddym(i,end-1);
end
% Linearized A_p matrix
Ap = [
     0         0         0    1.0000         0         0;
     0         0         0         0    1.0000         0;
     0         0         0         0         0    1.0000;
     0         0         0 -459.3346         0         0;
     0   17.7919   -0.4000         0 -407.0246   50.4402;
     0   -2.2048    5.1150         0   50.4402 -645.0500
];

% Linearized B_p matrix
Bp = [
     0         0         0;
     0         0         0;
     0         0         0;
 126.7404         0         0;
     0  112.3069  -13.9176;
     0  -13.9176  177.9833
];

% C_p matrix (position output)
Cp = [
     1     0     0     0     0     0;
     0     1     0     0     0     0;
     0     0     1     0     0     0
];


% PART 3: ASPR Filter and Adaptive Law Initialization

% ASPR Filter settings (as in the paper)
Dp = diag([0.1, 0.1, 0.1]);   % Gain matrix for each joint
tau = 0.1;                    % Filter time constant
alpha = Ts / (tau + Ts);      % Discrete filter coefficient

% Initialize filtered outputs
zp = zeros(3, N);    % Plant filtered output
zm = zeros(3, N);    % Reference model filtered output

% Adaptive gain initialization
Ke = diag([600, 600, 600]);   % Increase to make ez more influential
Kx = 2.0 * eye(6);            % Increase reference state contribution
Ku = diag([20, 20, 20]);      % Stronger push from reference input

% Construct block gain matrix T (used in adaptation laws)
T = blkdiag(Ke, Kx, Ku);
Tbar = T;

% Initialize adaptive matrices
Kr = zeros(3, 12, N);   % Composite adaptive gain (for each joint)
KI = zeros(3, 12);      % Integral term
Kp = zeros(3, 12);      % Proportional term

% Initialize control signals and errors
up = zeros(3, N);       % Control input to plant
um = r;                 % Reference input (same as r)
ez = zeros(3, N);       % Augmented tracking error


% PART 4: Main Simulation Loop (Direct MRAC Control)
for k = 1:N-1
    % STEP 1: Safe causal filtering using previous step values ---
    if k > 1
        zp(:,k) = (1 - alpha) * zp(:,k-1) + alpha * (yp(:,k-1) + Dp * up(:,k-1));
        zm(:,k) = (1 - alpha) * zm(:,k-1) + alpha * (ym(:,k-1) + Dp * um(:,k-1));
    else
        zp(:,k) = zeros(3,1);
        zm(:,k) = zeros(3,1);
    end

    % STEP 2: Augmented tracking error
    ez(:,k) = zm(:,k) - zp(:,k);

    % STEP 3: Regressor vector r(t) = [e_z; x_m; u_m]
    r_vec = [ez(:,k); xm(:,k); um(:,k)];  % 12 x 1

    % STEP 4: Adaptive Law: Update K_r = K_p + K_I
    for i = 1:3
        scalar_T = T(i,i);  % Weight (scalar)
        Kp(i,:) = (ez(i,k) * r_vec') * scalar_T;
        dKI = (ez(i,k) * r_vec') * scalar_T;
        KI(i,:) = KI(i,:) + Ts * dKI;
        Kr(i,:,k) = Kp(i,:) + KI(i,:);
    end

    % STEP 5: Control law
    for i = 1:3
        up(i,k) = Kr(i,:,k) * r_vec;
    end

    % STEP 6: Plant dynamics update
    % --- Modify system dynamics during payload period ---
    Ap_now = Ap;
    Bp_now = Bp;

    if t(k) > 10 && t(k) < 30
    % Simulate added payload inertia and actuator load
    Ap_now(5,5) = Ap_now(5,5) - 500;   % Joint 2 inertia effect
    Ap_now(6,6) = Ap_now(6,6) - 250;   % Joint 3 inertia effect

    Bp_now(5,2) = Bp_now(5,2) * 0.5;   % Joint 2 weakened
    Bp_now(6,3) = Bp_now(6,3) * 0.5;   % Joint 3 weakened
    end

    % --- Plant update using modified matrices ---
    xp(:,k+1) = xp(:,k) + Ts * (Ap_now * xp(:,k) + Bp_now * up(:,k));

    yp(:,k+1) = Cp * xp(:,k+1);
end

% Final values at last time step
zp(:,N) = zp(:,N-1);
zm(:,N) = zm(:,N-1);
ez(:,N) = zm(:,N) - zp(:,N);


% PART 5: Plotting Results

% Plot 1: Joint Tracking Performance
figure;
for i = 1:3
    subplot(3,1,i);
    plot(t, yp(i,:), 'b', 'LineWidth', 1.5); hold on;
    plot(t, ym(i,:), 'r--', 'LineWidth', 1.5);
    ylabel(['q_', num2str(i), ' (rad)']);
    legend('Actual', 'Reference');
    grid on;
    title(['Joint ', num2str(i), ' Tracking']);
end
xlabel('Time (s)');
sgtitle('Joint Position Tracking Performance');

% Plot 2: Control Inputs
figure;
for i = 1:3
    subplot(3,1,i);
    plot(t, up(i,:), 'LineWidth', 1.5);
    ylabel(['u_', num2str(i), ' (V)']);
    title(['Control Input - Joint ', num2str(i)]);
    grid on;
end
xlabel('Time (s)');
sgtitle('Control Signals (Voltage Inputs)');

% Plot 3: Augmented Error ez
figure;
for i = 1:3
    subplot(3,1,i);
    plot(t, ez(i,:), 'LineWidth', 1.5);
    ylabel(['e_z_', num2str(i)]);
    title(['Augmented Error - Joint ', num2str(i)]);
    grid on;
end
xlabel('Time (s)');
sgtitle('Augmented Tracking Errors');

% Plot 4: Adaptive Gain Evolution (Ke terms only for illustration)
figure;
for i = 1:3
    subplot(3,1,i);
    plot(t, squeeze(Kr(i,1,:)), 'LineWidth', 1.5); hold on;
    plot(t, squeeze(Kr(i,2,:)), '--', 'LineWidth', 1.5);
    plot(t, squeeze(Kr(i,3,:)), ':', 'LineWidth', 1.5);
    legend('Ke_1','Ke_2','Ke_3');
    ylabel(['Joint ', num2str(i)]);
    title(['Adaptive Gain (Ke block) - Joint ', num2str(i)]);
    grid on;
end
xlabel('Time (s)');
sgtitle('Evolution of Adaptive Gains (Partial View)');

% PART 6: Plot Comparison Between Adaptive Gains and Ideal Controller Gains

% === Define Ideal Gain Matrix (K_r^*) ===
Kr_star = [
    0 0 0 -0.1973 0 0 3.5453 0 0 0.1973 0 0;
    0 0 0 0 -0.3832 -0.0176 0 3.5343 -0.0070 0 0.2248 0.0176;
    0 0 0 0 -0.0176 -0.1706 0 -0.0070 3.5675 0 0.0176 0.1418
];

% === Define key gains to plot ===
% Format: [joint_index, gain_index]
selected = [
    1, 6;   % Joint 1 - Reference State x3 (q3 velocity)
    1, 9;   % Joint 1 - Reference Input u1
    2, 5;   % Joint 2 - Reference State x2 (q2 position)
    2, 8;   % Joint 2 - Reference State x5 (q2 velocity)
    2, 11;  % Joint 2 - Reference Input u2
    3, 6;   % Joint 3 - Reference State x3 (q3 position)
    3, 9;   % Joint 3 - Reference State x6 (q3 velocity)
    3, 12;  % Joint 3 - Reference Input u3
];

% Full descriptive labels for readability
labels = {
    'Joint 1 Gain on Reference State x_3 (q_3 velocity)', ...
    'Joint 1 Gain on Reference Input u_1', ...
    'Joint 2 Gain on Reference State x_2 (q_2 position)', ...
    'Joint 2 Gain on Reference State x_5 (q_2 velocity)', ...
    'Joint 2 Gain on Reference Input u_2', ...
    'Joint 3 Gain on Reference State x_3 (q_3 position)', ...
    'Joint 3 Gain on Reference State x_6 (q_3 velocity)', ...
    'Joint 3 Gain on Reference Input u_3'
};

% Create a figure with 4x2 tile layout
figure('Name','Estimated Adaptive Gains vs Ideal Gains','NumberTitle','off');
tiledlayout(4,2);

colors = lines(length(selected));

for i = 1:size(selected,1)
    joint = selected(i,1);
    gain_idx = selected(i,2);
    nexttile;

    % Estimated gain
    plot(t, squeeze(Kr(joint, gain_idx, :)), 'Color', colors(i,:), ...
        'LineWidth', 1.5, 'DisplayName', 'Estimated');

    hold on;
    % Ideal gain
    yline(Kr_star(joint, gain_idx), '--', 'Color', colors(i,:), ...
        'LineWidth', 1.5, 'DisplayName', 'Ideal');

    title(labels{i}, 'Interpreter', 'none');
    xlabel('Time (s)');
    ylabel('Gain Value');
    legend('Location', 'best');
    grid on;
end

sgtitle('Selected Adaptive Gain Components Compared to Ideal MRAC Gains');
