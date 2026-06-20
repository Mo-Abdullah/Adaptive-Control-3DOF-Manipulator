% PD_3DOF_Simulation
% Baseline simulation for the 3-DOF manipulator with actuator dynamics,
% friction, payload variation, noise, and disturbance torque. It compares a
% fixed-gain PD controller with a simple per-joint direct MRAC baseline.
%
% Run from the repository root:
%   run("code/matlab/indirect/PD_3DOF_Simulation.m")
clear; clc; close all;

%% Physical and actuator parameters
p.m2 = 0.89;
p.m3 = 0.25;
p.La = 0.24;
p.L2 = 0.1184;
p.L3 = 0.12;
p.J1 = 0.0278;
p.J2 = 0.0122;
p.J3 = 0.0015;
p.Bm = 1e-4;
p.Bg = 0.01;
p.Jm = 71e-7;
p.Jg = 0.053;
p.n  = 65.5;
p.Ra = 2.49;
p.KA = 8.5;
p.Km = 0.0458;
p.Kb = 0.0458;
p.g  = 9.81;
p.Jeq = p.n^2*p.Jm + p.Jg;
p.Beq = p.n^2*p.Bm + p.Bg;
p.s = p.Ra/(p.n*p.Km*p.KA);
p.cvis = (p.Beq + (p.n^2*p.Km*p.Kb)/p.Ra);

%% Plant nonidealities
ctrl.umin = -12;
ctrl.umax =  12;

ctrl.tau_u  = 0.03;
ctrl.du_max = 800;

ctrl.noise_pos_deg = [0.25; 0.25; 0.25];
ctrl.tau_qf = 0.02;
ctrl.use_meas = true;

p.Fc = [0.9; 1.2; 0.6];
p.Fs = [1.4; 1.8; 1.0];
p.vs = [0.03; 0.03; 0.03];
p.Fv = [0.15; 0.18; 0.12];
p.eps = 1e-3;
p.fric_var = 0.35;
p.fric_w   = 0.7;

p.tau_dist_amp = [0.6; 0.8; 0.5];
p.tau_dist_w   = 6.0;

%% Profiles
ctrl.ref     = @(t) deg2rad(ref_profile_deg_scurve(t));
ctrl.payload = @(t) payload_profile_full(t);

%% Case A: PD
ctrl_pd = ctrl;
ctrl_pd.mode = "PD";
ctrl_pd.Kp = diag([10 10 10]);
ctrl_pd.Kd = diag([0 0 0]);   % keep 0 to expose realism effects

%% Case B: Direct MRAC
ctrl_mr = ctrl;
ctrl_mr.mode = "MRAC";

% Reference model (2nd order): qdd_m + 2*zeta*wn qd_m + wn^2 q_m = wn^2 r
ctrl_mr.wn   = [6; 6; 6];        % rad/s  (tune)
ctrl_mr.zeta = [1.0; 1.0; 1.0];  % critical-ish damping

% Direct MRAC: u_i = theta_i' * phi_i, phi_i = [r_i; y_i; ydot_i]
% theta states adapt: theta_dot = -Gamma * phi * e - sigma*Gamma*theta
ctrl_mr.Gamma = diag([40 40 8]);   % per-joint gains for [r y ydot]
ctrl_mr.sigma = 1.5;              % sigma-mod to prevent drift

% Initial theta starts near PD-like behavior:
% u ~= Kp*r - Kp*y - Kd*ydot
Kp0 = 10; Kd0 = 0;
theta0 = repmat([Kp0; -Kp0; -Kd0], 3, 1);  % 9x1 (stacked for joints)

%% Simulate both
Tend = 15;
opts = odeset('RelTol',1e-7,'AbsTol',1e-9);

% PD state: [q(3); qd(3); uact(3); qf(3)] = 12
x0_pd = zeros(12,1);
ode_pd = @(t,x) manip_ode_realistic(t,x,p,ctrl_pd);
[t_pd,x_pd] = ode45(ode_pd,[0 Tend],x0_pd,opts);

% MRAC state: [q(3); qd(3); uact(3); qf(3); qm(3); qdm(3); theta(9)] = 27
x0_mr = zeros(27,1);
x0_mr(1:12) = 0;                 % q qd uact qf
x0_mr(13:18) = 0;                % reference model states
x0_mr(19:27) = theta0;           % CORRECT (9 elements)
ode_mr = @(t,x) manip_ode_realistic_mrac(t,x,p,ctrl_mr);
[t_mr,x_mr] = ode45(ode_mr,[0 Tend],x0_mr,opts);

%% Logs for plotting
[qpd,rpd,updc,upda] = reconstruct_logs(t_pd,x_pd,ctrl_pd);
[qmr,rmr,umrc,umra,theta_log] = reconstruct_logs_mrac(t_mr,x_mr,ctrl_mr);

%% Plot: tracking (PD vs MRAC)
figure(1);
for i=1:3
    subplot(3,1,i);
    plot(t_pd, rad2deg(qpd(:,i))); hold on; grid on;
    plot(t_mr, rad2deg(qmr(:,i)));
    plot(t_pd, rad2deg(rpd(:,i)),'--');
    hold off;
    ylabel(sprintf('q_%d [deg]',i));
    if i==1, legend('PD','MRAC','ref','Location','best'); end
end
xlabel('time [s]');

%% Plot: applied actuator input (PD vs MRAC)
figure(2);
for i=1:3
    subplot(3,1,i);
    plot(t_pd, upda(:,i)); hold on; grid on;
    plot(t_mr, umra(:,i));
    plot(t_pd, updc(:,i),'--');
    plot(t_mr, umrc(:,i),'--');
    hold off;
    ylabel(sprintf('u_%d [V]',i));
    if i==1, legend('u_{act} PD','u_{act} MRAC','u_{cmd} PD','u_{cmd} MRAC','Location','best'); end
end
xlabel('time [s]');

%% Plot: MRAC parameters (theta) (optional)
figure(3);
names = {'\theta_r','\theta_y','\theta_{\dot y}'};
for j=1:3 % per joint
    subplot(3,1,j);
    idx = (j-1)*3 + (1:3);
    plot(t_mr, theta_log(:,idx)); grid on;
    ylabel(sprintf('joint %d',j));
    if j==1, legend(names{:},'Location','best'); end
end
xlabel('time [s]');

%% ======================= FUNCTIONS =======================

function dx = manip_ode_realistic(t, x, p, ctrl)
    q    = x(1:3);
    qd   = x(4:6);
    uact = x(7:9);
    qf   = x(10:12);

    r = ctrl.ref(t);

    L  = ctrl.payload(t);
    pp = p;
    pp.m2 = p.m2 + L.dm2;  pp.m3 = p.m3 + L.dm3;
    pp.J2 = p.J2 + L.dJ2;  pp.J3 = p.J3 + L.dJ3;
    pp.L2 = p.L2 + L.dL2;  pp.L3 = p.L3 + L.dL3;

    if ctrl.use_meas
        nq = deg2rad(ctrl.noise_pos_deg(:)).*noise_vec(t);
        q_meas = q + nq;
        qf_dot = (q_meas - qf)/max(ctrl.tau_qf,1e-6);
        qd_est = (q_meas - qf)/max(ctrl.tau_qf,1e-6);
    else
        q_meas = q;
        qf_dot = zeros(3,1);
        qd_est = qd;
    end

    u_cmd = pd_u(q_meas, qd_est, r, ctrl);
    u_act_dot = (u_cmd - uact)/max(ctrl.tau_u,1e-6);
    if isfinite(ctrl.du_max)
        u_act_dot = min(max(u_act_dot, -ctrl.du_max), ctrl.du_max);
    end

    [M,Pmat,d] = model_matrices(q, qd, pp);
    tau_f = friction_torque(qd, t, pp);
    tau_d = disturbance_torque(t, pp);

    qdd = M \ (uact - Pmat*qd - d - tau_f - tau_d);

    dx = [qd; qdd; u_act_dot; qf_dot];
end

function dx = manip_ode_realistic_mrac(t, x, p, ctrl)
    % x = [q(3); qd(3); uact(3); qf(3); qm(3); qdm(3); theta(9)]
    q    = x(1:3);
    qd   = x(4:6);
    uact = x(7:9);
    qf   = x(10:12);
    qm   = x(13:15);
    qdm  = x(16:18);
    theta= x(19:27);

    r = ctrl.ref(t);

    % payload
    L  = ctrl.payload(t);
    pp = p;
    pp.m2 = p.m2 + L.dm2;  pp.m3 = p.m3 + L.dm3;
    pp.J2 = p.J2 + L.dJ2;  pp.J3 = p.J3 + L.dJ3;
    pp.L2 = p.L2 + L.dL2;  pp.L3 = p.L3 + L.dL3;

    % measured signals
    if ctrl.use_meas
        nq = deg2rad(ctrl.noise_pos_deg(:)).*noise_vec(t);
        q_meas = q + nq;
        qf_dot = (q_meas - qf)/max(ctrl.tau_qf,1e-6);
        ydot   = (q_meas - qf)/max(ctrl.tau_qf,1e-6);
        y      = q_meas;
    else
        qf_dot = zeros(3,1);
        y = q;
        ydot = qd;
    end

    % reference model dynamics (per joint)
    wn = ctrl.wn(:); zt = ctrl.zeta(:);
    qddm = -2*zt.*wn.*qdm - (wn.^2).*qm + (wn.^2).*r;
    qm_dot  = qdm;
    qdm_dot = qddm;

    % tracking error for MRAC
    e = y - qm;  % per joint

    % control + adaptation
    [u_cmd, theta_dot] = mrac_u(y, ydot, r, e, theta, ctrl);

    % actuator dynamics
    u_act_dot = (u_cmd - uact)/max(ctrl.tau_u,1e-6);
    if isfinite(ctrl.du_max)
        u_act_dot = min(max(u_act_dot, -ctrl.du_max), ctrl.du_max);
    end

    % plant
    [M,Pmat,d] = model_matrices(q, qd, pp);
    tau_f = friction_torque(qd, t, pp);
    tau_d = disturbance_torque(t, pp);
    qdd = M \ (uact - Pmat*qd - d - tau_f - tau_d);

    dx = [qd; qdd; u_act_dot; qf_dot; qm_dot; qdm_dot; theta_dot];
end

function u = pd_u(q, qd_est, r, ctrl)
    e  = r - q;
    ed = -qd_est;
    u = ctrl.Kp*e + ctrl.Kd*ed;
    u = min(max(u, ctrl.umin), ctrl.umax);
end

function [u, theta_dot] = mrac_u(y, ydot, r, e, theta, ctrl)
    % per joint: u_i = theta_i' * [r_i; y_i; ydot_i]
    u = zeros(3,1);
    theta_dot = zeros(9,1);

    G = ctrl.Gamma;  % 3x3
    sig = ctrl.sigma;

    for i=1:3
        idx = (i-1)*3 + (1:3);
        th  = theta(idx);

        phi = [r(i); y(i); ydot(i)];
        u(i) = th.'*phi;

        % sigma-modified gradient MRAC (direct)
        th_dot = -G*phi*e(i) - sig*(G*th);

        theta_dot(idx) = th_dot;
    end

    % saturation (important)
    u = min(max(u, ctrl.umin), ctrl.umax);
end

function [M,P,d] = model_matrices(q, qd, p)
    q2=q(2); q3=q(3);
    qd1=qd(1); qd3=qd(3);
    s = p.s;

    M11 = s*( p.J1 + p.Jeq ...
        + p.m2*p.L2^2*sin(q2)^2 ...
        + p.m3*p.La^2*sin(q2)^2 ...
        + p.m3*p.L3^2*sin(q3)^2 ...
        + 2*p.m3*p.La*p.L3*sin(q2)*sin(q3) );

    M22 = s*( p.J2 + p.Jeq + p.m2*p.L2^2 + p.m3*p.La^2 );
    M23 = s*( p.m3*p.L3*p.La*cos(q2 - q3) );
    M33 = s*( p.J3 + p.Jeq + p.m3*p.L3^2 );

    M = [M11 0   0;
         0   M22 M23;
         0   M23 M33];

    P11 = s*p.cvis; P22 = s*p.cvis; P33 = s*p.cvis;

    P12 = s*( 2*p.m2*p.L2^2*sin(q2)*cos(q2)*qd1 ...
            + 2*p.m3*p.L3*p.La*cos(q2)*sin(q3)*qd1 ...
            + 2*p.m3*p.La^2*sin(q2)*cos(q2)*qd1 );

    P13 = s*( 2*p.m3*p.L3^2*sin(q3)*cos(q3)*qd1 ...
            + 2*p.m3*p.L3*p.La*sin(q2)*cos(q3)*qd1 );

    P21 = -s*( p.m2*p.L2^2*sin(q2)*qd1 ...
             + p.m3*p.La^2*sin(q2)*cos(q2)*qd1 ...
             + p.m3*p.La*p.L3*sin(q3)*cos(q2)*qd1 );

    P23 = s*( p.m3*p.L3*p.La*qd3*sin(q2 - q3) );

    P31 = -s*( p.m3*p.L3^2*sin(q3)*cos(q3)*qd1 ...
             + p.m3*p.L3*p.La*sin(q2)*cos(q3)*qd1 );

    P32 = s*( p.m3*p.L3*p.La*qd3*sin(q3 - q2) );

    P = [P11 P12 P13;
         P21 P22 P23;
         P31 P32 P33];

    d21 = -s*( p.m2*p.g*p.L2*sin(q2) + p.m3*p.g*p.La*sin(q2) );
    d31 = -s*( p.m3*p.g*p.L3*sin(q3) );
    d = [0; d21; d31];
end

function tau_f = friction_torque(qd, t, p)
    k = 1 + p.fric_var*sin(p.fric_w*t);

    v = qd;
    sgn = tanh(v./max(p.eps,1e-6));
    abs_v = sqrt(v.^2 + p.eps^2);
    sv = exp(-(abs_v./max(p.vs,1e-6)).^2);

    Fc_eff = p.Fc.*(1 - sv);
    Fs_eff = p.Fs.*sv;

    tau_coul = k*(Fc_eff + Fs_eff).*sgn;
    tau_visc = k*(p.Fv).*v;

    tau_f = tau_coul + tau_visc;
end

function tau_d = disturbance_torque(t, p)
    tau_d = p.tau_dist_amp .* sin(p.tau_dist_w*t) .* [1; 0.7; 0.9];
end

function rdeg = ref_profile_deg_scurve(t)
    T  = [0  3  6  9 12 15];
    R1 = [-45  30 -20  45   0  15];
    R2 = [-45  30 -20  45   0  15];
    R3 = [-45  30 -20  45   0  15];
    rdeg = [ scurve_pw(t,T,R1);
             scurve_pw(t,T,R2);
             scurve_pw(t,T,R3) ];
end

function y = scurve_pw(t, T, Y)
    if t <= T(1), y = Y(1); return; end
    if t >= T(end), y = Y(end); return; end
    k = find(T <= t, 1, 'last');
    if k == numel(T), k = numel(T)-1; end
    t0 = T(k); t1 = T(k+1);
    y0 = Y(k); y1 = Y(k+1);
    s = (t - t0)/max(t1 - t0, 1e-9);
    h = 6*s^5 - 15*s^4 + 10*s^3;
    y = y0 + (y1 - y0)*h;
end

function L = payload_profile_full(t)
    L.dm2 = 0; L.dm3 = 0;
    L.dJ2 = 0; L.dJ3 = 0;
    L.dL2 = 0; L.dL3 = 0;

    if t < 3
        return;
    end
    if t < 9
        L.dm2 = 0.4; L.dm3 = 0.8;
        L.dJ2 = 0.004; L.dJ3 = 0.002;
        L.dL2 = 0.010; L.dL3 = 0.020;
        return;
    end
    if t < 12
        L.dm2 = 0.6; L.dm3 = 1.2;
        L.dJ2 = 0.008; L.dJ3 = 0.004;
        L.dL2 = 0.015; L.dL3 = 0.030;
        return;
    end
    if t < 15
        L.dm2 = 0.2; L.dm3 = 0.4;
        L.dJ2 = 0.002; L.dJ3 = 0.001;
        L.dL2 = 0.006; L.dL3 = 0.012;
        return;
    end
end

function nv = noise_vec(t)
    nv = zeros(3,1);
    nv(1) = 0.9*sin(19.0*t) + 0.4*sin(41.0*t + 0.7) + 0.2*sin(73.0*t + 1.4);
    nv(2) = 0.8*sin(17.0*t + 0.3) + 0.5*sin(39.0*t + 1.1) + 0.2*sin(67.0*t + 0.9);
    nv(3) = 0.7*sin(23.0*t + 0.2) + 0.5*sin(45.0*t + 0.8) + 0.2*sin(81.0*t + 1.7);
    nv = tanh(nv);
end

function [qlog,rlog,ucmd,uact] = reconstruct_logs(t,x,ctrl)
    qlog = x(:,1:3);
    uact = x(:,7:9);

    rlog = zeros(numel(t),3);
    ucmd = zeros(numel(t),3);
    qf   = x(:,10:12);

    for k=1:numel(t)
        tk = t(k);
        r = ctrl.ref(tk);
        rlog(k,:) = r.';

        nq = deg2rad(ctrl.noise_pos_deg(:)).*noise_vec(tk);
        q_meas = qlog(k,:).' + nq;
        qd_est = (q_meas - qf(k,:).')/max(ctrl.tau_qf,1e-6);

        u = pd_u(q_meas, qd_est, r, ctrl);
        ucmd(k,:) = u.';
    end
end

function [qlog,rlog,ucmd,uact,theta_log] = reconstruct_logs_mrac(t,x,ctrl)
    qlog = x(:,1:3);
    uact = x(:,7:9);
    qf   = x(:,10:12);
    qm   = x(:,13:15);
    theta_log = x(:,19:27);

    rlog = zeros(numel(t),3);
    ucmd = zeros(numel(t),3);

    for k=1:numel(t)
        tk = t(k);
        r = ctrl.ref(tk);
        rlog(k,:) = r.';

        nq = deg2rad(ctrl.noise_pos_deg(:)).*noise_vec(tk);
        y = qlog(k,:).' + nq;
        ydot = (y - qf(k,:).')/max(ctrl.tau_qf,1e-6);

        e = y - qm(k,:).';

        [u,~] = mrac_u(y, ydot, r, e, theta_log(k,:).', ctrl);
        ucmd(k,:) = u.';
    end
end
