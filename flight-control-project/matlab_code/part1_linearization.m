%% ========================================================================
%  Part 1: Missile Longitudinal Dynamics Linearization
%  Course: Flight Control and Guidance - Final Project
%  Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
%  ========================================================================
%  This script performs Jacobian linearization of missile longitudinal
%  dynamics at a trim condition, computes transfer functions, and
%  analyzes open-loop characteristics.
%  ========================================================================

clear; clc; close all;

%% 1.1 Nonlinear Longitudinal Dynamics
% The nonlinear state equations for missile longitudinal dynamics:
%   alpha_dot = q + (QS/(mV)) * [Cz0 + Cz_delta * delta]
%   q_dot     = (QSd/Iyy) * [CM0 + CMq*(d/(2V))*q + CM_delta*delta]
%   az        = (QS/m) * [Cz0 + Cz_delta * delta]
%
% States: x = [alpha; q], Input: u = delta, Output: y = [az; q]

fprintf('=== Part 1: Missile Longitudinal Dynamics Linearization ===\n\n');

%% 1.2 Operating Point Parameters
% Missile parameters at trim: alpha_e = 0 deg, h_e = 0 m, M_e = 2.0
alpha_e = 0;        % deg, trim angle of attack
h_e     = 0;        % m, trim altitude
M_e     = 2.0;      % Mach number at trim
V       = M_e * 340; % m/s, velocity (speed of sound ~ 340 m/s)
d       = 0.2;      % m, reference length (diameter)
S       = pi*(d/2)^2; % m^2, reference area
Q       = 0.5 * 1.225 * V^2; % Pa, dynamic pressure (sea level)
m       = 150;      % kg, missile mass
Iyy     = 30;       % kg*m^2, pitch moment of inertia

fprintf('Operating Point Parameters:\n');
fprintf('  Mach number     = %.1f\n', M_e);
fprintf('  Velocity        = %.1f m/s\n', V);
fprintf('  Dynamic pressure= %.2f Pa\n', Q);
fprintf('  Reference area  = %.6f m^2\n', S);
fprintf('  Mass            = %.1f kg\n', m);
fprintf('  Iyy             = %.1f kg*m^2\n\n', Iyy);

%% 1.3 Linearized Coefficients (from course notes)
% Given linearized coefficients at alpha_e=0, M_e=2.0:
Z_alpha  = -1.3853;     % 1/s
Z_delta  = -0.63462;    % 1/s
M_alpha  = -333.32;     % 1/s^2
M_q      = -0.80783;    % 1/s
M_delta  = -837.03;     % 1/s^2
A_alpha  = -942.77;     % m/s^2
A_delta  = -431.88;     % m/s^2

fprintf('Linearized Stability Derivatives:\n');
fprintf('  Z_alpha  = %8.4f  1/s\n', Z_alpha);
fprintf('  Z_delta  = %8.4f  1/s\n', Z_delta);
fprintf('  M_alpha  = %8.2f  1/s^2\n', M_alpha);
fprintf('  M_q      = %8.4f  1/s\n', M_q);
fprintf('  M_delta  = %8.2f  1/s^2\n', M_delta);
fprintf('  A_alpha  = %8.2f  m/s^2\n', A_alpha);
fprintf('  A_delta  = %8.2f  m/s^2\n\n', A_delta);

%% 1.4 State-Space Model
% Linearized state space: x_dot = A*x + B*u, y = C*x + D*u
% States: x = [alpha; q], Input: u = delta, Outputs: y = [az; q]

A = [Z_alpha,  1;
     M_alpha,  M_q];

B = [Z_delta;
     M_delta];

C = [A_alpha, 0;
     0,       1];

D = [A_delta;
     0];

sys = ss(A, B, C, D);

fprintf('State-Space Matrices:\n');
fprintf('  A = [%8.4f  %8.4f]\n', A(1,1), A(1,2));
fprintf('      [%8.2f  %8.4f]\n\n', A(2,1), A(2,2));

fprintf('  B = [%8.4f]\n', B(1));
fprintf('      [%8.2f]\n\n', B(2));

%% 1.5 Open-Loop Eigenvalue Analysis
eigenvalues = eig(A);
fprintf('Open-Loop Eigenvalues:\n');
for i = 1:length(eigenvalues)
    fprintf('  lambda_%d = %.4f + %.4fi\n', i, real(eigenvalues(i)), imag(eigenvalues(i)));
end

% Natural frequency and damping ratio
[wn, zeta] = damp(A);
fprintf('\nNatural Frequencies and Damping Ratios:\n');
for i = 1:length(wn)
    fprintf('  Mode %d: wn = %.4f rad/s, zeta = %.6f\n', i, wn(i), zeta(i));
end

% Check stability
if all(real(eigenvalues) < 0)
    fprintf('\n  => Open-loop system is STABLE (all eigenvalues have negative real parts)\n');
else
    fprintf('\n  => Open-loop system is UNSTABLE\n');
end

%% 1.6 Transfer Functions
% Transfer function from delta to az (G_az)
G_az = tf(sys(1,1));
[num_az, den_az] = tfdata(G_az, 'v');
fprintf('\nTransfer Function G_az(s) = az(s)/delta(s):\n');
fprintf('  Numerator:   ');
fprintf('%.2f ', num_az);
fprintf('\n  Denominator: ');
fprintf('%.4f ', den_az);
fprintf('\n');

% Verify against formula:
% G_az(s) = [A_delta*s^2 + (A_alpha*Z_delta - (Z_alpha+M_q)*A_delta)*s
%             + A_alpha*M_delta - A_delta*M_alpha + (A_delta*Z_alpha - A_alpha*Z_alpha)] /
%            [s^2 - (Z_alpha+M_q)*s + Z_alpha*M_q - M_alpha]
den_formula = [1, -(Z_alpha+M_q), Z_alpha*M_q - M_alpha];
fprintf('\n  Denominator (formula): ');
fprintf('%.4f ', den_formula);
fprintf('\n');

% Transfer function from delta to q (G_q)
G_q = tf(sys(2,1));
[num_q, den_q] = tfdata(G_q, 'v');
fprintf('\nTransfer Function G_q(s) = q(s)/delta(s):\n');
fprintf('  Numerator:   ');
fprintf('%.2f ', num_q);
fprintf('\n  Denominator: ');
fprintf('%.4f ', den_q);
fprintf('\n');

% Verify: G_q(s) = [M_delta*s + (M_alpha*Z_delta - M_delta*Z_alpha)] /
%                    [s^2 - (Z_alpha+M_q)*s + Z_alpha*M_q - M_alpha]
num_q_formula = [M_delta, M_alpha*Z_delta - M_delta*Z_alpha];
fprintf('  Numerator (formula): %.4f %.4f\n', num_q_formula(1), num_q_formula(2));

%% 1.7 Non-Minimum Phase Analysis
zeros_az = zero(G_az);
fprintf('\nZeros of G_az(s):\n');
for i = 1:length(zeros_az)
    fprintf('  z_%d = %.4f\n', i, zeros_az(i));
end

if any(real(zeros_az) > 0)
    fprintf('  => Non-minimum phase system (RHP zero exists)\n');
    fprintf('  => This is characteristic of TAIL-CONTROLLED missiles\n');
    fprintf('  => Initial response is in opposite direction to command\n');
end

zeros_q = zero(G_q);
fprintf('\nZeros of G_q(s):\n');
for i = 1:length(zeros_q)
    fprintf('  z_%d = %.4f\n', i, zeros_q(i));
end
if all(real(zeros_q) < 0)
    fprintf('  => Minimum phase system\n');
end

%% 1.8 Step Response Plots
figure('Position', [100 100 1200 500]);

% Step response of pitch rate
subplot(1,2,1);
step(G_q, 5);
title('Open-Loop Pitch Rate Step Response');
xlabel('Time (s)');
ylabel('Pitch Rate q (rad/s)');
grid on;

% Step response of acceleration
subplot(1,2,2);
step(G_az, 5);
title('Open-Loop Acceleration Step Response (Non-Minimum Phase)');
xlabel('Time (s)');
ylabel('Acceleration a_z (m/s^2)');
grid on;

saveas(gcf, 'results/openloop_step_response.png');
fprintf('\nOpen-loop step response plots saved.\n');

%% 1.9 Pole-Zero Map
figure('Position', [100 100 1200 500]);

subplot(1,2,1);
pzmap(G_q);
title('Pole-Zero Map: G_q(s)');
grid on;

subplot(1,2,2);
pzmap(G_az);
title('Pole-Zero Map: G_az(s) - Non-Minimum Phase');
grid on;

saveas(gcf, 'results/pole_zero_map.png');
fprintf('Pole-zero maps saved.\n');

%% 1.10 Bode Plot
figure('Position', [100 100 1200 500]);

subplot(1,2,1);
bode(G_q);
title('Bode Plot: G_q(s)');
grid on;

subplot(1,2,2);
bode(G_az);
title('Bode Plot: G_az(s)');
grid on;

saveas(gcf, 'results/bode_plot.png');
fprintf('Bode plots saved.\n');

%% 1.11 Simple Pendulum Linearization Example
fprintf('\n=== Bonus: Simple Pendulum Linearization ===\n');
g = 9.81;
L = 1.0;
c = 0.1; % damping coefficient

% Equilibrium 1: theta_e = 0 (hanging down)
A_pend1 = [0 1; -g/L -c];
eigs1 = eig(A_pend1);
fprintf('At theta_e = 0 (stable equilibrium):\n');
fprintf('  Eigenvalues: %.4f + %.4fi, %.4f - %.4fi\n', ...
    real(eigs1(1)), imag(eigs1(1)), real(eigs1(2)), imag(eigs1(2)));
fprintf('  System is stable (oscillatory)\n');

% Equilibrium 2: theta_e = pi (inverted)
A_pend2 = [0 1; g/L -c];
eigs2 = eig(A_pend2);
fprintf('\nAt theta_e = pi (unstable equilibrium):\n');
fprintf('  Eigenvalues: %.4f, %.4f\n', real(eigs2(1)), real(eigs2(2)));
if any(real(eigs2) > 0)
    fprintf('  System is UNSTABLE (saddle point)\n');
end

% Simulate both linearized systems
figure('Position', [100 100 1200 500]);
t = 0:0.01:10;

subplot(1,2,1);
sys1 = ss(A_pend1, [0;1], [1 0], 0);
[yl1, tl1] = impulse(sys1, t);
plot(tl1, yl1, 'b', 'LineWidth', 1.5);
title('Linearized Pendulum at \theta_e = 0 (Stable)');
xlabel('Time (s)'); ylabel('\theta (rad)');
grid on;

subplot(1,2,2);
sys2 = ss(A_pend2, [0;1], [1 0], 0);
[yl2, tl2] = impulse(sys2, t);
plot(tl2, yl2, 'r', 'LineWidth', 1.5);
title('Linearized Pendulum at \theta_e = \pi (Unstable)');
xlabel('Time (s)'); ylabel('\theta (rad)');
grid on;

saveas(gcf, 'results/pendulum_linearization.png');
fprintf('Pendulum linearization plots saved.\n');

fprintf('\n=== Part 1 Complete ===\n');
