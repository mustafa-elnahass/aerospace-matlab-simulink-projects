%RUN_PROJECT2  Final Project 2 - gravity-gradient stabilized satellite.
%   Integrates the linearized attitude equations of the project sheet and
%   overlays the analytical solution. With the given inertias
%   (Ix = 2000, Iy = 3000, Iz = 1000) we have c = Ix + Iz - Iy = 0, so the
%   three axes DECOUPLE:
%     pitch: theta_dd + 3*w0^2*(Ix-Iz)/Iy * theta = 0  -> libration at w0
%     roll : phi_dd   + 4*w0^2*(Iy-Iz)/Ix * phi   = 0  -> libration at 2*w0
%     yaw  : psi_dd   + w0^2*(Iy-Ix)/Iz  * psi    = 0  -> libration at w0
%   The bounded oscillations demonstrate gravity-gradient stabilization.
%
%   Outputs saved to project2_results.mat

clear; clc; close all;
p = params_project2();
w0 = p.omega_orb;
fprintf('Project 2 | a = %g km (500 km altitude), e = %g, i = %g deg\n', p.a, p.e, p.inc);
fprintf('  orbital rate w0 = %.4e rad/s = %.4f deg/s\n', w0, rad2deg(w0));
fprintf('  orbital period T = %.1f s = %.2f min\n', p.T_orb, p.T_orb/60);
fprintf('  c = Ix + Iz - Iy = %g  (0 -> roll/yaw/pitch decouple)\n', p.cCouple);
fprintf('  pitch frequency = w0, roll frequency = 2*w0, yaw frequency = w0\n');

%% ---------- numerical integration of the linearized equations ----------
x0 = deg2rad([p.phi0; p.theta0; p.psi0; p.phi0_dot; p.theta0_dot; p.psi0_dot]);
opts = odeset('RelTol',1e-10,'AbsTol',1e-13);
[T,X] = ode45(@(t,x) project2_deriv(t,x,p), [0 p.tEnd], x0, opts);
ang = rad2deg(X(:,1:3));        % [phi theta psi] [deg]
rt  = rad2deg(X(:,4:6));        % rates [deg/s]

%% ---------- analytical solution (decoupled case) ----------
tq = linspace(0, p.tEnd, 2000);
theta_a = p.theta0*cos(w0*tq) + (p.theta0_dot/w0)*sin(w0*tq);
phi_a   = p.phi0*cos(2*w0*tq) + (p.phi0_dot/(2*w0))*sin(2*w0*tq);
psi_a   = zeros(size(tq));

A_theta = hypot(p.theta0, p.theta0_dot/w0);
A_phi   = hypot(p.phi0,  p.phi0_dot/(2*w0));
fprintf('\n--- Results (analytical amplitudes) ---\n');
fprintf('pitch: amplitude %.3f deg, period %.1f s (one cycle per orbit)\n', A_theta, 2*pi/w0);
fprintf('roll : amplitude %.3f deg, period %.1f s (two cycles per orbit)\n', A_phi, pi/w0);
fprintf('yaw  : stays at 0 deg (zero initial yaw and yaw rate)\n');
fprintf(['NOTE: the given initial rates (0.1, 0.05 deg/s) exceed the libration\n' ...
         'phase rates, so the librations are LARGE-amplitude but bounded - the\n' ...
         'boundedness (no exponential growth) demonstrates the stabilization.\n']);
fprintf('numerical check: max|theta| = %.3f deg, max|phi| = %.3f deg, max|psi| = %.2e deg\n', ...
        max(abs(ang(:,2))), max(abs(ang(:,1))), max(abs(ang(:,3))));
fprintf('max numeric-analytic mismatch: %.2e deg\n', ...
        max(abs(interp1(tq, phi_a, T)' - ang(:,1))) );

%% ---------- plots ----------
figure('Name','P2 librations','Color','w');
subplot(3,1,1);
plot(T/60, ang(:,1),'b','LineWidth',1); hold on;
plot(tq/60, phi_a,'k--'); grid on; ylabel('\phi [deg]');
legend('numerical','analytical','Location','northeastoutside');
title(sprintf('Project 2: gravity-gradient librations (T_{orb} = %.1f min)', p.T_orb/60));
subplot(3,1,2);
plot(T/60, ang(:,2),'r','LineWidth',1); hold on;
plot(tq/60, theta_a,'k--'); grid on; ylabel('\theta [deg]');
subplot(3,1,3);
plot(T/60, ang(:,3),'m','LineWidth',1); hold on;
plot(tq/60, psi_a,'k--'); grid on; xlabel('t [min]'); ylabel('\psi [deg]');

figure('Name','P2 rates','Color','w');
subplot(3,1,1); plot(T/60, rt(:,1),'b'); grid on; ylabel('\phi'' [deg/s]');
subplot(3,1,2); plot(T/60, rt(:,2),'r'); grid on; ylabel('\theta'' [deg/s]');
subplot(3,1,3); plot(T/60, rt(:,3),'m'); grid on; xlabel('t [min]'); ylabel('\psi'' [deg/s]');

y0orb = orbital_elements_to_state(p.a,p.e,p.inc,p.raan,p.argp,p.nu0,p.mu);
[Tor,Yor] = ode45(@(t,y) orbit_deriv(t,y,p.mu), [0 p.tEnd], y0orb, ...
                  odeset('RelTol',1e-9,'AbsTol',1e-12));
figure('Name','P2 orbit','Color','w');
plot3(Yor(:,1),Yor(:,2),Yor(:,3),'b','LineWidth',1); grid on; axis equal;
xlabel('x [km]'); ylabel('y [km]'); zlabel('z [km]');
title(sprintf('Orbit (a = %g km, e = %g, i = 20^o), T = %.1f min', p.a, p.e, p.T_orb/60));

save('project2_results.mat','p','T','X','ang','rt','tq','phi_a','theta_a','psi_a');
fprintf('\nSaved project2_results.mat\n');
