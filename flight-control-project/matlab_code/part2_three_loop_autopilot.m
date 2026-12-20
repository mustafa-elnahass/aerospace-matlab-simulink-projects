%% ========================================================================
%  Part 2: Three-Loop Autopilot Design (Nesline's Structure)
%  Course: Flight Control and Guidance - Final Project
%  Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
%  ========================================================================
%  This script designs a conventional three-loop autopilot for a missile
%  using the Nesline control structure with time-scale separation.
%  ========================================================================

clear; clc; close all;

fprintf('=== Part 2: Three-Loop Autopilot Design ===\n\n');

%% 2.1 Linearized Missile Model (from Part 1)
Z_alpha  = -1.3853;
Z_delta  = -0.63462;
M_alpha  = -333.32;
M_q      = -0.80783;
M_delta  = -837.03;
A_alpha  = -942.77;
A_delta  = -431.88;

A = [Z_alpha,  1;
     M_alpha,  M_q];
B = [Z_delta;
     M_delta];
C_az = [A_alpha, 0];
D_az = A_delta;
C_q  = [0, 1];
D_q  = 0;

sys_az = ss(A, B, C_az, D_az);
sys_q  = ss(A, B, C_q, D_q);

fprintf('Linearized Missile Model Loaded.\n');

%% 2.2 Time-Scale Separation Concept
% Inner loop (fast): pitch rate q controlled by fin deflection delta
% Outer loop (slow): acceleration az controlled by pitch rate command qc
%
% Inner loop transfer function:
%   G_q(s) = q(s)/delta(s) = [M_delta*s + (M_alpha*Z_delta - M_delta*Z_alpha)]
%                              / [s^2 - (Z_alpha+M_q)*s + Z_alpha*M_q - M_alpha]

G_q = tf(sys_q);
G_az = tf(sys_az);

fprintf('\nInner Loop TF G_q(s):\n');
disp(G_q);
fprintf('Outer Loop TF G_az(s):\n');
disp(G_az);

%% 2.3 Inner Loop Design: Pitch Rate Feedback
% Inner loop: delta_c = omega_i * integral(q_c - q) - K_R * q
% This is a PI-type controller on pitch rate
%
% The inner loop compensator H_inner(s) = omega_i/s + K_R = (omega_i + K_R*s)/s

% Design specifications for inner loop:
% - Desired natural frequency: wn_inner ~ 30 rad/s
% - Desired damping ratio: zeta_inner ~ 0.7

wn_inner_desired = 30;
zeta_inner_desired = 0.707;

fprintf('\n--- Inner Loop Design ---\n');
fprintf('Desired wn_inner = %.1f rad/s\n', wn_inner_desired);
fprintf('Desired zeta_inner = %.3f\n', zeta_inner_desired);

%% 2.3.1 Rate Feedback Only (Case 2: stable & poor-damped)
% First, design with rate feedback only: delta = -K_R * q
% Closed loop: A_cl = A - B*K_R*C_q

K_R_values = [0.001, 0.005, 0.01, 0.05, 0.1];

figure('Position', [100 100 800 600]);
hold on;
colors = lines(length(K_R_values));

for i = 1:length(K_R_values)
    K_R = K_R_values(i);
    A_cl = A - B * K_R * C_q;
    sys_cl = ss(A_cl, B, C_q, 0);
    [y, t] = step(sys_cl, 3);
    plot(t, y, 'Color', colors(i,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('K_R = %.3f', K_R));
end
xlabel('Time (s)');
ylabel('Pitch Rate q (rad/s)');
title('Inner Loop Step Response with Rate Feedback Only');
legend('Location', 'best');
grid on;
hold off;
saveas(gcf, 'results/innerloop_rate_feedback.png');
fprintf('Rate feedback comparison plot saved.\n');

%% 2.3.2 Root Locus for Rate Feedback Loop
figure('Position', [100 100 800 600]);
rlocus(G_q);
title('Root Locus: Pitch Rate Loop (Rate Feedback)');
sgrid;
saveas(gcf, 'results/innerloop_rootlocus.png');
fprintf('Root locus plot saved.\n');

%% 2.4 Three-Loop Autopilot Design
% Three-loop structure (Nesline's autopilot):
%   Outer loop: q_c = K_A * (K_DC * az_c - az)
%   Inner loop: delta_c = omega_i * integral(q_c - q) - K_R * q
%
% Gains to design: K_A, K_DC, omega_i, K_R

fprintf('\n--- Three-Loop Autopilot Design ---\n');

% Step 1: Design inner loop first
% Choose K_R and omega_i

% With integral + rate feedback: delta = omega_i/s * (q_c - q) - K_R * q
% Open loop for inner loop: L_inner = G_q * (omega_i/s + K_R)

% Design approach: Use root locus to select gains
% Start with K_R for damping
K_R = 0.02;   % Rate feedback gain
omega_i = 15;  % Integral gain (1/s)

fprintf('Initial gains: K_R = %.3f, omega_i = %.1f\n', K_R, omega_i);

% Inner loop compensator
H_inner = tf([K_R, omega_i], [1, 0]); % (K_R*s + omega_i)/s

% Inner loop open-loop transfer function
L_inner = G_q * H_inner;

% Inner loop closed-loop
sys_inner_cl = feedback(L_inner, 1);

% Check inner loop characteristics
[wn_inner, zeta_inner] = damp(sys_inner_cl);
fprintf('\nInner Loop Closed-Loop Characteristics:\n');
for i = 1:length(wn_inner)
    fprintf('  Mode %d: wn = %.2f rad/s, zeta = %.4f\n', i, wn_inner(i), zeta_inner(i));
end

% Step response of inner loop
figure('Position', [100 100 800 500]);
step(sys_inner_cl, 2);
title('Inner Loop (Pitch Rate) Closed-Loop Step Response');
xlabel('Time (s)'); ylabel('Pitch Rate q (rad/s)');
grid on;
saveas(gcf, 'results/innerloop_closedloop.png');
fprintf('Inner loop step response saved.\n');

%% 2.5 Outer Loop Design: Acceleration Feedback
% The outer loop uses the closed inner loop as the plant
% q_c = K_A * (K_DC * az_c - az)
% The acceleration response to pitch rate command through inner loop

% From the linearized model:
% az = A_alpha * alpha + A_delta * delta
% We need the transfer function from q_c to az

% Build the full three-loop system
% State vector: [alpha; q; q_integral]
% where q_integral = integral of (q_c - q)

% Extended state-space for three-loop autopilot
A_ext = [Z_alpha,       1,       0;
         M_alpha,       M_q,     0;
         0,             -1,      0];  % q_integral

% Control: delta = omega_i * (q_c - q) - K_R * q = omega_i * q_c - (omega_i + K_R) * q
% But we also need q_c = K_A * (K_DC * az_c - az)
% az = A_alpha * alpha + A_delta * delta

% For the outer loop, treat the inner closed loop as a second-order system
% and design K_A to achieve desired bandwidth separation

K_A = 0.003;     % Acceleration gain
K_DC = 1.0;      % DC gain adjustment

fprintf('\nOuter Loop Gains: K_A = %.4f, K_DC = %.2f\n', K_A, K_DC);

%% 2.6 Full Three-Loop Closed-Loop Simulation
% State: x = [alpha; q; integral_q_error]
% az = A_alpha * alpha + A_delta * delta
% q_c = K_A * (K_DC * az_c - az)
% delta = omega_i * integral(q_c - q) - K_R * q

% Build closed-loop system with all three loops
% Augmented state: [alpha; q; e_int] where e_int = integral(q_c - q)

A_cl3 = [Z_alpha,                                  1,                      0;
         M_alpha,                                  M_q,                    0;
         -K_A*A_alpha*omega_i, -(1 + K_A*0 + K_R*omega_i + K_A*A_delta*M_delta*omega_i), omega_i];

% Simplified: build using Simulink-like approach in state space
% Let's use the general feedback interconnection

% Plant (missile): x_dot = A*x + B*delta, az = C_az*x + D_az*delta
% Controller: 
%   q_c = K_A * (K_DC * az_c - az) = K_A*K_DC*az_c - K_A*az
%   e_q = q_c - q
%   delta = omega_i * integral(e_q) - K_R * q

% Let's build this step by step
% Augmented state: z = [alpha; q; e_int] (e_int = integral of e_q)
% e_q = K_A*K_DC*az_c - K_A*(C_az*x + D_az*delta) - C_q*x
% delta = omega_i * e_int - K_R * C_q * x

% Substitute delta into the equations:
% delta = omega_i * e_int - K_R * [0 1] * [alpha; q]
% delta = omega_i * e_int - K_R * q

% e_q_dot = -K_A * az_dot - q_dot + K_A*K_DC*az_c_dot
% For step input az_c, az_c_dot = 0 after t=0
% e_q_dot = -K_A*(C_az*(A*x + B*delta) + D_az*delta_dot) - (C_q*(A*x + B*delta))

% This is getting complex; let's use a simpler formulation
% with the integral state directly

% Full augmented system:
% [alpha_dot]   [Z_alpha  1     0  ] [alpha]   [Z_delta]              [0]
% [q_dot    ] = [M_alpha  M_q   0  ] [q    ] + [M_delta] * delta  +   [0] * az_c
% [e_int_dot]   [K_A*C_az -1-... 0  ] [e_int]   [...]                 [K_A*K_DC]

% Let's compute numerically
% delta = omega_i * e_int - K_R * q
% e_q = K_A*(K_DC*az_c - az) - q
% e_int_dot = e_q

% Substitute az = A_alpha*alpha + A_delta*delta:
% e_q = K_A*K_DC*az_c - K_A*(A_alpha*alpha + A_delta*delta) - q
% e_q = K_A*K_DC*az_c - K_A*A_alpha*alpha - K_A*A_delta*(omega_i*e_int - K_R*q) - q
% e_q = K_A*K_DC*az_c - K_A*A_alpha*alpha + K_A*A_delta*K_R*q - K_A*A_delta*omega_i*e_int - q

% e_int_dot = e_q
% alpha_dot = Z_alpha*alpha + q + Z_delta*(omega_i*e_int - K_R*q)
% q_dot = M_alpha*alpha + M_q*q + M_delta*(omega_i*e_int - K_R*q)

A_3loop = [Z_alpha,                             1 - Z_delta*K_R,          Z_delta*omega_i;
           M_alpha,                             M_q - M_delta*K_R,       M_delta*omega_i;
           -K_A*A_alpha,                        -1 + K_A*A_delta*K_R,   -K_A*A_delta*omega_i];

B_3loop = [0; 0; K_A*K_DC];

C_3loop = [A_alpha, 0, A_delta*omega_i;   % az output (simplified)
           0,       1, 0;                   % q output
           0,       0, 1];                  % e_int output

% Actually, let me be more careful with the az output
% az = A_alpha*alpha + A_delta*delta = A_alpha*alpha + A_delta*(omega_i*e_int - K_R*q)
C_3loop = [A_alpha, -A_delta*K_R, A_delta*omega_i;   % az output
           0,       1,             0;                   % q output
           0,       0,             1];                  % e_int output
D_3loop = [0; 0; 0];

sys_3loop = ss(A_3loop, B_3loop, C_3loop, D_3loop);

% Check eigenvalues
eigs_3loop = eig(A_3loop);
fprintf('\nThree-Loop Closed-Loop Eigenvalues:\n');
for i = 1:length(eigs_3loop)
    fprintf('  lambda_%d = %.4f + %.4fi\n', i, real(eigs_3loop(i)), imag(eigs_3loop(i)));
end

[wn_3, zeta_3] = damp(A_3loop);
fprintf('\nThree-Loop Natural Frequencies and Damping Ratios:\n');
for i = 1:length(wn_3)
    fprintf('  Mode %d: wn = %.2f rad/s, zeta = %.4f\n', i, wn_3(i), zeta_3(i));
end

if all(real(eigs_3loop) < 0)
    fprintf('\n  => Three-loop closed-loop system is STABLE\n');
end

%% 2.7 Step Response of Three-Loop Autopilot
figure('Position', [100 100 1200 800]);

% Acceleration response
subplot(2,2,1);
step(sys_3loop(1,1), 5);
title('Acceleration Step Response (Three-Loop Autopilot)');
xlabel('Time (s)'); ylabel('a_z (m/s^2)');
grid on;

% Pitch rate response
subplot(2,2,2);
step(sys_3loop(2,1), 5);
title('Pitch Rate Response');
xlabel('Time (s)'); ylabel('q (rad/s)');
grid on;

% Integral state
subplot(2,2,3);
step(sys_3loop(3,1), 5);
title('Integral State Response');
xlabel('Time (s)'); ylabel('e_{int}');
grid on;

% Fin deflection (reconstructed)
subplot(2,2,4);
sys_delta = ss(A_3loop, B_3loop, [0, -K_R, omega_i], 0);
step(sys_delta, 5);
title('Fin Deflection Command');
xlabel('Time (s)'); ylabel('\delta (rad)');
grid on;

saveas(gcf, 'results/threeloop_step_response.png');
fprintf('\nThree-loop step response saved.\n');

%% 2.8 Comparison: Open-Loop vs Closed-Loop
figure('Position', [100 100 1200 500]);

subplot(1,2,1);
step(G_az, 5); hold on;
step(sys_3loop(1,1), 5);
legend('Open-Loop', 'Three-Loop Closed-Loop', 'Location', 'best');
title('Acceleration Response Comparison');
xlabel('Time (s)'); ylabel('a_z (m/s^2)');
grid on;

subplot(1,2,2);
step(G_q, 5); hold on;
step(sys_3loop(2,1), 5);
legend('Open-Loop', 'Three-Loop Closed-Loop', 'Location', 'best');
title('Pitch Rate Response Comparison');
xlabel('Time (s)'); ylabel('q (rad/s)');
grid on;

saveas(gcf, 'results/openloop_vs_closedloop.png');
fprintf('Open-loop vs closed-loop comparison saved.\n');

%% 2.9 Gain Sensitivity Analysis
fprintf('\n--- Gain Sensitivity Analysis ---\n');

K_A_vals = [0.001, 0.003, 0.005, 0.008];
figure('Position', [100 100 800 600]);
hold on;
colors = lines(length(K_A_vals));

for i = 1:length(K_A_vals)
    K_A_test = K_A_vals(i);
    A_test = [Z_alpha,                             1 - Z_delta*K_R,          Z_delta*omega_i;
              M_alpha,                             M_q - M_delta*K_R,       M_delta*omega_i;
              -K_A_test*A_alpha,                   -1 + K_A_test*A_delta*K_R,   -K_A_test*A_delta*omega_i];
    B_test = [0; 0; K_A_test*K_DC];
    C_test = [A_alpha, -A_delta*K_R, A_delta*omega_i];
    sys_test = ss(A_test, B_test, C_test, 0);
    
    [y, t] = step(sys_test, 5);
    plot(t, y, 'Color', colors(i,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('K_A = %.3f', K_A_test));
end
xlabel('Time (s)'); ylabel('a_z (m/s^2)');
title('Effect of K_A on Acceleration Step Response');
legend('Location', 'best'); grid on; hold off;
saveas(gcf, 'results/gain_sensitivity_KA.png');
fprintf('K_A sensitivity plot saved.\n');

%% 2.10 Rate Feedback Gain Sensitivity
K_R_vals = [0.01, 0.02, 0.05, 0.1];
figure('Position', [100 100 800 600]);
hold on;
colors = lines(length(K_R_vals));

for i = 1:length(K_R_vals)
    K_R_test = K_R_vals(i);
    A_test = [Z_alpha,                             1 - Z_delta*K_R_test,          Z_delta*omega_i;
              M_alpha,                             M_q - M_delta*K_R_test,       M_delta*omega_i;
              -K_A*A_alpha,                        -1 + K_A*A_delta*K_R_test,   -K_A*A_delta*omega_i];
    B_test = [0; 0; K_A*K_DC];
    C_test = [A_alpha, -A_delta*K_R_test, A_delta*omega_i];
    sys_test = ss(A_test, B_test, C_test, 0);
    
    [y, t] = step(sys_test, 5);
    plot(t, y, 'Color', colors(i,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('K_R = %.2f', K_R_test));
end
xlabel('Time (s)'); ylabel('a_z (m/s^2)');
title('Effect of K_R on Acceleration Step Response');
legend('Location', 'best'); grid on; hold off;
saveas(gcf, 'results/gain_sensitivity_KR.png');
fprintf('K_R sensitivity plot saved.\n');

%% 2.11 Integral Gain Sensitivity
omega_i_vals = [5, 10, 15, 25, 40];
figure('Position', [100 100 800 600]);
hold on;
colors = lines(length(omega_i_vals));

for i = 1:length(omega_i_vals)
    omega_i_test = omega_i_vals(i);
    A_test = [Z_alpha,                             1 - Z_delta*K_R,          Z_delta*omega_i_test;
              M_alpha,                             M_q - M_delta*K_R,       M_delta*omega_i_test;
              -K_A*A_alpha,                        -1 + K_A*A_delta*K_R,   -K_A*A_delta*omega_i_test];
    B_test = [0; 0; K_A*K_DC];
    C_test = [A_alpha, -A_delta*K_R, A_delta*omega_i_test];
    sys_test = ss(A_test, B_test, C_test, 0);
    
    [y, t] = step(sys_test, 5);
    plot(t, y, 'Color', colors(i,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('\\omega_i = %.0f', omega_i_test));
end
xlabel('Time (s)'); ylabel('a_z (m/s^2)');
title('Effect of \omega_i on Acceleration Step Response');
legend('Location', 'best'); grid on; hold off;
saveas(gcf, 'results/gain_sensitivity_omegai.png');
fprintf('omega_i sensitivity plot saved.\n');

%% 2.12 Nichols Chart for Three-Loop System
figure('Position', [100 100 800 600]);
% Open-loop of the entire three-loop system
% For Nichols, compute the open-loop TF
L_3loop = tf([K_A*K_DC], [1]) * tf([1], [1 0]) * G_az;
nichols(L_3loop);
title('Nichols Chart: Three-Loop Autopilot');
grid on;
saveas(gcf, 'results/nichols_chart.png');
fprintf('Nichols chart saved.\n');

fprintf('\n=== Part 2 Complete ===\n');
