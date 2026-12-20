%% ========================================================================
%  Part 3: Fixed-Wing UAV Guidance - Path Following Algorithm
%  Course: Flight Control and Guidance - Final Project
%  Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
%  ========================================================================
%  Based on: Randal W. Beard, Timothy W. McLain, 
%            "Small Unmanned Aircraft: Theory and Practice" (2012)
%  Designs guidance algorithms for straight-line and orbit following.
%  ========================================================================

clear; clc; close all;

fprintf('=== Part 3: UAV Guidance Algorithm Design ===\n\n');

%% 3.1 Aerosonde UAV Parameters (from Beard & McLain Appendix E.2)
% Aerosonde UAV parameters
S_wing  = 0.55;      % m^2, wing area
b_wing  = 2.8956;    % m, wingspan
c_wing  = 0.18994;   % m, mean chord
m_uav   = 25;        % kg, mass
rho     = 1.2682;    % kg/m^3, air density
g       = 9.81;      % m/s^2

Jx      = 0.8244;    % kg*m^2
Jy      = 1.135;     % kg*m^2
Jz      = 1.756;     % kg*m^2
Jxz     = 0.1204;    % kg*m^2

% Trim conditions
V_trim  = 25;        % m/s, trim airspeed

fprintf('Aerosonde UAV Parameters:\n');
fprintf('  Wing area     = %.2f m^2\n', S_wing);
fprintf('  Wingspan      = %.2f m\n', b_wing);
fprintf('  Mean chord    = %.4f m\n', c_wing);
fprintf('  Mass          = %.1f kg\n', m_uav);
fprintf('  Trim airspeed = %.1f m/s\n\n', V_trim);

%% 3.2 Autopilot Model for Guidance
% From Chapter 9 of Beard & McLain:
% The closed-loop autopilot can be modeled as first-order systems:
%   Va(s)/Va_c(s) = 1 / (tau_Va * s + 1)
%   h(s)/h_c(s)   = 1 / (tau_h * s + 1)
%   chi(s)/chi_c(s) = 1 / (tau_chi * s + 1)

% Approximate closed-loop time constants (after autopilot design)
tau_Va  = 1.0;    % s, airspeed time constant
tau_h   = 2.0;    % s, altitude time constant
tau_chi = 1.5;    % s, course angle time constant

fprintf('Autopilot Time Constants:\n');
fprintf('  tau_Va  = %.1f s\n', tau_Va);
fprintf('  tau_h   = %.1f s\n', tau_h);
fprintf('  tau_chi = %.1f s\n\n', tau_chi);

%% 3.3 Straight-Line Path Following
% Algorithm from Beard & McLain Chapter 10.1
% For a straight-line path defined by two waypoints r1 and r2:
%   1. Compute path direction chi_q = atan2(r2_y - r1_y, r2_x - r1_x)
%   2. Compute cross-track error e_y
%   3. Command course angle: chi_c = chi_q + chi_inf * (2/pi) * atan(k_path * e_y)

% Path following gains
k_path  = 0.5;     % Path following gain
chi_inf = pi/4;    % Maximum course correction angle (45 deg)

fprintf('Straight-Line Path Following Parameters:\n');
fprintf('  k_path  = %.2f\n', k_path);
fprintf('  chi_inf = %.2f rad (%.1f deg)\n\n', chi_inf, chi_inf*180/pi);

% Define waypoints
waypoints = [0   0;
             500 0;
             500 500;
             0   500;
             0   0];  % Square path

% Simulate straight-line path following
dt = 0.1;
t_final = 200;
t = 0:dt:t_final;

% State initialization
pn = 0; pe = 0;    % Position (North, East) [m]
h  = 100;           % Altitude [m]
Va = V_trim;        % Airspeed [m/s]
chi = 0;            % Course angle [rad]

% Storage
pos_n = zeros(length(t), 1);
pos_e = zeros(length(t), 1);
course = zeros(length(t), 1);
Va_hist = zeros(length(t), 1);

% Wind model (constant wind)
wind_n = -2;   % m/s
wind_e = 1;    % m/s

current_segment = 1;
chi_c = 0;

for k = 1:length(t)
    pos_n(k) = pn;
    pos_e(k) = pe;
    course(k) = chi;
    Va_hist(k) = Va;
    
    % Current waypoint segment
    r1 = waypoints(current_segment, :);
    if current_segment < size(waypoints, 1)
        r2 = waypoints(current_segment + 1, :);
    else
        r2 = waypoints(1, :);
    end
    
    % Path direction
    chi_q = atan2(r2(2) - r1(2), r2(1) - r1(1));
    
    % Cross-track error (using rotation to path frame)
    R_pi = [cos(chi_q) sin(chi_q); -sin(chi_q) cos(chi_q)];
    e_path = R_pi * [pn - r1(1); pe - r1(2)];
    e_y = e_path(2);  % Cross-track error
    
    % Along-track distance
    e_x = e_path(1);
    
    % Desired course angle
    chi_c = chi_q + chi_inf * (2/pi) * atan(k_path * e_y);
    
    % Check if we should switch to next waypoint
    d_to_next = norm([r2(1) - pn, r2(2) - pe]);
    if d_to_next < 20  % Switch radius
        current_segment = current_segment + 1;
        if current_segment >= size(waypoints, 1)
            current_segment = 1;
        end
    end
    
    % Update course angle (first-order autopilot response)
    chi_dot = (chi_c - chi) / tau_chi;
    chi = chi + chi_dot * dt;
    
    % Update position (considering wind)
    Vg_n = Va * cos(chi) + wind_n;
    Vg_e = Va * sin(chi) + wind_e;
    pn = pn + Vg_n * dt;
    pe = pe + Vg_e * dt;
end

% Plot straight-line path following
figure('Position', [100 100 800 600]);
plot(waypoints(:,1), waypoints(:,2), 'ro-', 'LineWidth', 2, 'MarkerSize', 10, ...
    'DisplayName', 'Desired Path');
hold on;
plot(pos_n, pos_e, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Actual Path');
xlabel('North (m)'); ylabel('East (m)');
title('Straight-Line Path Following with Wind');
legend('Location', 'best'); grid on; axis equal;
hold off;
saveas(gcf, 'results/straightline_following.png');
fprintf('Straight-line path following plot saved.\n');

%% 3.4 Orbit Following
% Algorithm from Beard & McLain Chapter 10.2
% For orbit following around center (c_n, c_e) with radius R_orbit:
%   Direction: d = 1 (CW) or d = -1 (CCW)
%   chi_c = atan2(pe - c_e, pn - c_n) + d * pi/2
%         + chi_inf * (2/pi) * atan(k_orbit * (d - d_orbit))
%   where d_orbit is the distance from orbit center

R_orbit = 200;    % m, orbit radius
c_n = 300;        % m, orbit center North
c_e = 300;        % m, orbit center East
d_orbit = 1;     % 1 = CW, -1 = CCW
k_orbit = 0.5;   % Orbit following gain

fprintf('Orbit Following Parameters:\n');
fprintf('  Orbit radius = %.0f m\n', R_orbit);
fprintf('  Center       = (%.0f, %.0f) m\n', c_n, c_e);
fprintf('  Direction    = %s\n\n', ternary(d_orbit==1, 'CW', 'CCW'));

% Simulate orbit following
t_final_orbit = 120;
t_orbit = 0:dt:t_final_orbit;

% Start from offset position
pn_o = c_n + R_orbit + 50;
pe_o = c_e;
chi_o = pi;

pos_n_o = zeros(length(t_orbit), 1);
pos_e_o = zeros(length(t_orbit), 1);

for k = 1:length(t_orbit)
    pos_n_o(k) = pn_o;
    pos_e_o(k) = pe_o;
    
    % Distance from orbit center
    dist = sqrt((pn_o - c_n)^2 + (pe_o - c_e)^2);
    
    % Desired orbit angle
    theta_orbit = atan2(pe_o - c_e, pn_o - c_n);
    
    % Course command for orbit following
    chi_c_o = theta_orbit + d_orbit * pi/2 + ...
        chi_inf * (2/pi) * atan(k_orbit * (dist - R_orbit));
    
    % Update course angle
    chi_dot = (chi_c_o - chi_o) / tau_chi;
    chi_o = chi_o + chi_dot * dt;
    
    % Update position
    Vg_n = Va * cos(chi_o) + wind_n;
    Vg_e = Va * sin(chi_o) + wind_e;
    pn_o = pn_o + Vg_n * dt;
    pe_o = pe_o + Vg_e * dt;
end

% Plot orbit following
figure('Position', [100 100 800 600]);
theta_circle = 0:0.01:2*pi;
plot(c_n + R_orbit*cos(theta_circle), c_e + R_orbit*sin(theta_circle), ...
    'r--', 'LineWidth', 2, 'DisplayName', 'Desired Orbit');
hold on;
plot(pos_n_o, pos_e_o, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Actual Path');
plot(c_n, c_e, 'k+', 'MarkerSize', 15, 'LineWidth', 2, 'DisplayName', 'Orbit Center');
xlabel('North (m)'); ylabel('East (m)');
title('Orbit Following with Wind');
legend('Location', 'best'); grid on; axis equal;
hold off;
saveas(gcf, 'results/orbit_following.png');
fprintf('Orbit following plot saved.\n');

%% 3.5 Dubins Path Planning
% From Beard & McLain Chapter 11.2
% A Dubins path consists of: Arc-Line-Arc or Arc-Arc-Arc

fprintf('--- Dubins Path Planning ---\n');

% Define start and end configurations
start_pos = [0; 0];       % Start position
start_angle = 0;           % Start heading (rad)
end_pos = [500; 400];     % End position
end_angle = pi/4;         % End heading (rad)
R_dubins = 50;            % Turn radius

% Compute Dubins path (CSC type: RSL, RSR, LSL, LSR)
% Simplified implementation for CSC paths

function path = compute_dubins_csc(p1, chi1, p2, chi2, R)
    % Compute center points for start and end arcs
    % Left turn center
    c1_L = p1 + R * [cos(chi1 + pi/2); sin(chi1 + pi/2)];
    c1_R = p1 + R * [cos(chi1 - pi/2); sin(chi1 - pi/2)];
    c2_L = p2 + R * [cos(chi2 + pi/2); sin(chi2 + pi/2)];
    c2_R = p2 + R * [cos(chi2 - pi/2); sin(chi2 - pi/2)];
    
    % Try all four CSC combinations and find shortest
    paths = cell(4, 1);
    lengths = inf(4, 1);
    types = {'RSR', 'RSL', 'LSR', 'LSL'};
    
    % RSR: start right, end right
    d = norm(c2_R - c1_R);
    if d >= 2*R
        theta = atan2(c2_R(2)-c1_R(2), c2_R(1)-c1_R(1));
        L = d - 2*R;
        arc1_start = atan2(p1(2)-c1_R(2), p1(1)-c1_R(1));
        arc1_end = theta - pi/2;
        paths{1} = struct('type','RSR','c1',c1_R,'c2',c2_R,...
            'arc1_start',arc1_start,'arc1_end',arc1_end,'R',R,'L',L);
        lengths(1) = abs(arc1_end - arc1_start)*R + L + pi*R;
    end
    
    % LSL: start left, end left
    d = norm(c2_L - c1_L);
    if d >= 2*R
        theta = atan2(c2_L(2)-c1_L(2), c2_L(1)-c1_L(1));
        L = d - 2*R;
        arc1_start = atan2(p1(2)-c1_L(2), p1(1)-c1_L(1));
        arc1_end = theta + pi/2;
        paths{2} = struct('type','LSL','c1',c1_L,'c2',c2_L,...
            'arc1_start',arc1_start,'arc1_end',arc1_end,'R',R,'L',L);
        lengths(2) = abs(arc1_end - arc1_start)*R + L + pi*R;
    end
    
    % Find shortest
    [~, idx] = min(lengths);
    path = paths{idx};
end

% Generate Dubins path points
dubins_path = compute_dubins_csc(start_pos, start_angle, end_pos, end_angle, R_dubins);

% For visualization, generate path points
n_pts = 500;
path_n = zeros(n_pts, 1);
path_e = zeros(n_pts, 1);

% Simple Dubins path visualization
theta_arc1 = linspace(start_angle + pi/2, start_angle + pi/2 + pi, n_pts/3);
arc1_n = start_pos(1) + R_dubins * cos(theta_arc1);
arc1_e = start_pos(2) + R_dubins * sin(theta_arc1);

% Straight segment
tangent_start = [arc1_n(end); arc1_e(end)];
theta_tangent = atan2(end_pos(2) - tangent_start(2), end_pos(1) - tangent_start(1));
line_pts = linspace(0, 1, n_pts/3);
line_n = tangent_start(1) + line_pts * (end_pos(1) - R_dubins*cos(end_angle) - tangent_start(1));
line_e = tangent_start(2) + line_pts * (end_pos(2) - R_dubins*sin(end_angle) - tangent_start(2));

% End arc
theta_arc2 = linspace(end_angle + pi/2, end_angle + pi/2 - pi, n_pts/3);
arc2_n = end_pos(1) + R_dubins * cos(theta_arc2);
arc2_e = end_pos(2) + R_dubins * sin(theta_arc2);

path_n = [arc1_n'; line_n'; arc2_n'];
path_e = [arc1_e'; line_e'; arc2_e'];

figure('Position', [100 100 800 600]);
plot(path_n, path_e, 'b-', 'LineWidth', 2, 'DisplayName', 'Dubins Path');
hold on;
plot(start_pos(1), start_pos(2), 'go', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', 'Start');
plot(end_pos(1), end_pos(2), 'rs', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', 'End');
% Draw heading arrows
quiver(start_pos(1), start_pos(2), 30*cos(start_angle), 30*sin(start_angle), 0, 'g', 'LineWidth', 2);
quiver(end_pos(1), end_pos(2), 30*cos(end_angle), 30*sin(end_angle), 0, 'r', 'LineWidth', 2);
xlabel('North (m)'); ylabel('East (m)');
title('Dubins Path Planning');
legend('Location', 'best'); grid on; axis equal;
hold off;
saveas(gcf, 'results/dubins_path.png');
fprintf('Dubins path plot saved.\n');

%% 3.6 Proportional Navigation Guidance Simulation
% From course lecture on PN Guidance

fprintf('\n--- Proportional Navigation Guidance ---\n');

% Missile and target parameters
VM = 800;    % m/s, missile speed
VT = 300;    % m/s, target speed
N_PN = 4;    % Navigation constant (N > 2 required)

% Initial conditions
R0 = 5000;          % m, initial range
sigma0 = 10*pi/180; % rad, initial LOS angle
gammaM0 = 15*pi/180; % rad, initial missile heading
gammaT0 = 160*pi/180; % rad, initial target heading

% Simulation parameters
dt_pn = 0.01;
t_max_pn = 20;

% Initialize
R_pn = R0;
sigma_pn = sigma0;
gammaM_pn = gammaM0;
gammaT_pn = gammaT0;

% Missile and target positions
xM = 0; yM = 0;
xT = R0 * cos(sigma0); yT = R0 * sin(sigma0);

% Storage
missile_pos = zeros(10000, 2);
target_pos  = zeros(10000, 2);
sigma_hist  = zeros(10000, 1);
R_hist      = zeros(10000, 1);
aM_hist     = zeros(10000, 1);
step_count  = 0;

for k = 1:10000
    step_count = k;
    missile_pos(k,:) = [xM, yM];
    target_pos(k,:)  = [xT, yT];
    sigma_hist(k) = sigma_pn;
    R_hist(k) = R_pn;
    
    % Check termination
    if R_pn < 5 || k*dt_pn > t_max_pn
        break;
    end
    
    % LOS rate
    sigma_dot = (VT*sin(gammaT_pn - sigma_pn) - VM*sin(gammaM_pn - sigma_pn)) / R_pn;
    
    % PN guidance command (PPN)
    aM = N_PN * VM * sigma_dot;
    aM_hist(k) = aM;
    
    % Update missile heading
    gammaM_dot = aM / VM;
    gammaM_pn = gammaM_pn + gammaM_dot * dt_pn;
    
    % Target maneuver (slight turn)
    gammaT_dot = 0.05;  % rad/s, target maneuver
    gammaT_pn = gammaT_pn + gammaT_dot * dt_pn;
    
    % Update positions
    xM = xM + VM * cos(gammaM_pn) * dt_pn;
    yM = yM + VM * sin(gammaM_pn) * dt_pn;
    xT = xT + VT * cos(gammaT_pn) * dt_pn;
    yT = yT + VT * sin(gammaT_pn) * dt_pn;
    
    % Update range and LOS
    dx = xT - xM;
    dy = yT - yM;
    R_pn = sqrt(dx^2 + dy^2);
    sigma_pn = atan2(dy, dx);
end

missile_pos = missile_pos(1:step_count, :);
target_pos  = target_pos(1:step_count, :);

% Plot PN engagement
figure('Position', [100 100 800 600]);
plot(missile_pos(:,1), missile_pos(:,2), 'b-', 'LineWidth', 2, 'DisplayName', 'Missile');
hold on;
plot(target_pos(:,1), target_pos(:,2), 'r-', 'LineWidth', 2, 'DisplayName', 'Target');
plot(missile_pos(1,1), missile_pos(1,2), 'bo', 'MarkerSize', 10, 'DisplayName', 'Missile Start');
plot(target_pos(1,1), target_pos(1,2), 'ro', 'MarkerSize', 10, 'DisplayName', 'Target Start');
plot(missile_pos(end,1), missile_pos(end,2), 'bx', 'MarkerSize', 15, 'LineWidth', 3, 'DisplayName', 'Intercept');
xlabel('X (m)'); ylabel('Y (m)');
title(sprintf('Proportional Navigation (N = %d, PPN)', N_PN));
legend('Location', 'best'); grid on; axis equal;
hold off;
saveas(gcf, 'results/pn_engagement.png');
fprintf('PN engagement plot saved.\n');

% Plot LOS rate and range
figure('Position', [100 100 1000 400]);
t_pn = (0:step_count-1) * dt_pn;

subplot(1,2,1);
plot(t_pn, sigma_hist(1:step_count)*180/pi, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('LOS Angle (deg)');
title('LOS Angle History'); grid on;

subplot(1,2,2);
plot(t_pn, R_hist(1:step_count), 'r-', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Range (m)');
title('Range History'); grid on;

saveas(gcf, 'results/pn_los_range.png');
fprintf('PN LOS and range plots saved.\n');

%% 3.7 PN with Different Navigation Constants
N_vals = [2, 3, 4, 5];
figure('Position', [100 100 800 600]);
hold on;
colors = lines(length(N_vals));

for j = 1:length(N_vals)
    N_test = N_vals(j);
    % Reset
    R_pn = R0; sigma_pn = sigma0;
    gammaM_pn = gammaM0; gammaT_pn = gammaT0;
    xM = 0; yM = 0;
    xT = R0 * cos(sigma0); yT = R0 * sin(sigma0);
    
    m_pos = zeros(10000, 2);
    step_c = 0;
    
    for k = 1:10000
        step_c = k;
        m_pos(k,:) = [xM, yM];
        
        if R_pn < 5 || k*dt_pn > t_max_pn
            break;
        end
        
        sigma_dot = (VT*sin(gammaT_pn - sigma_pn) - VM*sin(gammaM_pn - sigma_pn)) / R_pn;
        aM = N_test * VM * sigma_dot;
        gammaM_pn = gammaM_pn + (aM/VM) * dt_pn;
        gammaT_pn = gammaT_pn + 0.05 * dt_pn;
        
        xM = xM + VM * cos(gammaM_pn) * dt_pn;
        yM = yM + VM * sin(gammaM_pn) * dt_pn;
        xT = xT + VT * cos(gammaT_pn) * dt_pn;
        yT = yT + VT * sin(gammaT_pn) * dt_pn;
        
        dx = xT - xM; dy = yT - yM;
        R_pn = sqrt(dx^2 + dy^2);
        sigma_pn = atan2(dy, dx);
    end
    
    m_pos = m_pos(1:step_c, :);
    plot(m_pos(:,1), m_pos(:,2), 'Color', colors(j,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('N = %d', N_test));
end
plot(xT, yT), :)
        
        sigma_dot = (VT*sin(gammaT_pn - sigma_pn) - VM*sin(gammaM_pn - sigma_pn)) / R_pn;
        aM = N_PN * VM * sigma_dot;
        gammaM_dot = aM / VM;
        gammaM_pn = gammaM_pn + gammaM_dot * dt_pn;
        gammaT_dot = 0.05;
        gammaT_pn = gammaT_pn + gammaT_dot * dt_pn;
        
        xM = xM + VM * cos(gammaM_pn) * dt_pn;
        yM = yM + VM * sin(gammaM_pn) * dt_pn;
        xT = xT + VT * cos(gammaT_pn) * dt_pn;
        yT = yT + VT * sin(gammaT_pn) * dt_pn;
        
        dx = xT - xM; dy = yT - yM;
        R_pn = sqrt(dx^2 + dy^2);
        sigma_pn = atan2(dy, dx);
    end
    
    m_pos = m_pos(1:step_c, :);
    plot(m_pos(:,1), m_pos(:,2), 'Color', colors(mod(i-1,7)+1,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('N = %d', N_PN));
end

% Target trajectory (compute once)
xT_plot = zeros(1000,1); yT_plot = zeros(1000,1);
gammaT_plot = gammaT0;
xT_p = R0*cos(sigma0); yT_p = R0*sin(sigma0);
for k = 1:1000
    xT_plot(k) = xT_p; yT_plot(k) = yT_p;
    gammaT_plot = gammaT_plot + 0.05 * dt_pn;
    xT_p = xT_p + VT * cos(gammaT_plot) * dt_pn;
    yT_p = yT_p + VT * sin(gammaT_plot) * dt_pn;
end
plot(xT_plot, yT_plot, 'r--', 'LineWidth', 2, 'DisplayName', 'Target');

xlabel('X (m)'); ylabel('Y (m)');
title('PN Guidance with Different Navigation Constants');
legend('Location', 'best'); grid on; axis equal;
hold off;
saveas(gcf, 'results/pn_comparison.png');
fprintf('PN comparison plot saved.\n');

fprintf('\n=== Part 3 Complete ===\n');
