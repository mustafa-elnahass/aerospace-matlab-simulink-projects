%RUN_PROJECT1  Final Project 1 - spin-stabilized satellite simulation.
%   Runs two versions and plots/prints the results:
%     (a) "slide-exact": orbit + Euler equations (M=0) + linearized kinematics
%     (b) "full 6-DOF":  orbit + quaternion attitude + gravity-gradient torque
%   The two agree on the body rates; (b) additionally gives the true attitude
%   relative to the orbit frame (LVLH) and shows the spin axis stays fixed.
%
%   Outputs saved to project1_results.mat

clear; clc; close all;
p = params_project1();
fprintf('Project 1 | a = %g km, e = %g, i = %g deg\n', p.a, p.e, p.inc);
fprintf('  orbital rate    w0 = %.4e rad/s = %.4f deg/s\n', p.omega_orb, rad2deg(p.omega_orb));
fprintf('  orbital period  T  = %.1f s = %.2f min\n', p.T_orb, p.T_orb/60);
fprintf('  nutation rate   k  = %.4f rad/s -> period %.2f s\n', p.kNutation, 2*pi/p.kNutation);
fprintf('  nutation cone half-angle = %.3f deg\n', p.cone_deg);

opts = odeset('RelTol',1e-9,'AbsTol',1e-12);

%% ---------- (a) slide-exact model ----------
y0 = [orbital_elements_to_state(p.a,p.e,p.inc,p.raan,p.argp,p.nu0,p.mu);
      p.w0; zeros(3,1)];
[Ta,Ya] = ode45(@(t,y) project1_deriv_slide(t,y,p), [0 p.tEnd], y0, opts);
w_a   = Ya(:,7:9);                       % body rates (rel. orbit frame) [rad/s]
ang_a = rad2deg(Ya(:,10:12));
ang_a = mod(ang_a + 180, 360) - 180;     % wrap to (-180,180]

%% ---------- (b) full nonlinear 6-DOF with gravity-gradient torque ----------
w_BI0 = p.w0 + [0; -p.omega_orb; 0];     % body aligned with LVLH at t = 0
y0f   = [orbital_elements_to_state(p.a,p.e,p.inc,p.raan,p.argp,p.nu0,p.mu);
         [1;0;0;0]; w_BI0];
[Tb,Yb] = ode45(@(t,y) project1_deriv_full(t,y,p), [0 p.tEnd], y0f, opts);

nT = numel(Tb); ang_b = zeros(nT,3); w_bn = zeros(nT,3); tilt = zeros(nT,1);
xhat_I0 = [1;0;0];                       % initial spin axis (inertial)
for k = 1:nT
    r = Yb(k,1:3)'; v = Yb(k,4:6)'; q = Yb(k,7:10)'; wBI = Yb(k,11:13)';
    xh = v/norm(v); zh = -r/norm(r); yh = cross(zh,xh);
    R_I_L = [xh yh zh];
    ang_b(k,:) = rad2deg(quat_to_euler321(q, R_I_L))';
    C_B_L = quat_to_dcm(q).' * R_I_L;
    w_LN_B = C_B_L * [0; -p.omega_orb; 0];    % orbit-frame rotation in body axes
    w_bn(k,:) = rad2deg((wBI - w_LN_B)');     % body rates rel. orbit frame [deg/s]
    C_I_B = quat_to_dcm(q);
    tilt(k) = acosd(min(1,max(-1, C_I_B(:,1)'*xhat_I0)));
end
ang_b = mod(ang_b + 180, 360) - 180;

fprintf('\n--- Results ---\n');
fprintf('slide-exact: wx = %.4f deg/s (constant), |wy|,|wz| max = %.4f deg/s\n', ...
        rad2deg(mean(w_a(:,1))), max(abs(w_a(:,2:3)),[],1));
fprintf('full 6-DOF:  body rates rel. orbit frame vs slide model: max diff = %.2e deg/s\n', ...
        max(abs(w_bn - interp1(Ta, rad2deg(w_a), Tb))));
fprintf('             (diff = orbit-rate transport term, amplitude ~ w0 = %.4f deg/s,\n', rad2deg(p.omega_orb));
fprintf('              neglected by the linearized kinematics; the 18 s nutation matches)');
fprintf('spin axis tilt from initial inertial direction: max = %.3f deg (cone ~ %.3f deg)\n', ...
        max(tilt), p.cone_deg);
fprintf('full 6-DOF LVLH angles range: phi %.0f..%.0f deg, theta %.0f..%.0f deg\n', ...
        min(ang_b(:,1)), max(ang_b(:,1)), min(ang_b(:,2)), max(ang_b(:,2)));

%% ---------- plots ----------
tmin = Ta/60;

figure('Name','P1 body rates','Color','w');
subplot(2,1,1);
plot(tmin, rad2deg(w_a(:,1)),'b','LineWidth',1); grid on;
ylabel('\omega_x [deg/s]'); title('Project 1: spin rate about x (slide-exact model)');
subplot(2,1,2);
kz = Ta <= 150;
plot(Ta(kz), rad2deg(w_a(kz,2)),'r', Ta(kz), rad2deg(w_a(kz,3)),'b','LineWidth',1); grid on;
xlabel('t [s]'); ylabel('\omega_y,\omega_z [deg/s]');
legend('\omega_y','\omega_z','Location','eastoutside');
title(sprintf('Nutation of transverse rates (period = %.1f s, amplitude = %.4f deg/s)', ...
      2*pi/p.kNutation, norm(p.w0_deg(2:3))));

figure('Name','P1 orbit-frame angles (slide-exact)','Color','w');
subplot(3,1,1); plot(tmin, ang_a(:,1),'b'); grid on; ylabel('\phi [deg]');
title('Euler angles vs orbit frame (wrapped, linearized kinematics)');
subplot(3,1,2); plot(tmin, ang_a(:,2),'r'); grid on; ylabel('\theta [deg]');
subplot(3,1,3); plot(tmin, ang_a(:,3),'m'); grid on; xlabel('t [min]'); ylabel('\psi [deg]');

figure('Name','P1 full 6-DOF attitude','Color','w');
subplot(4,1,1); plot(Tb/60, ang_b(:,1),'b'); grid on; ylabel('\phi [deg]');
title('Full 6-DOF: LVLH angles (wrapped) and spin-axis tilt');
subplot(4,1,2); plot(Tb/60, ang_b(:,2),'r'); grid on; ylabel('\theta [deg]');
subplot(4,1,3); plot(Tb/60, ang_b(:,3),'m'); grid on; ylabel('\psi [deg]');
subplot(4,1,4); plot(Tb/60, tilt,'k'); grid on;
xlabel('t [min]'); ylabel('spin-axis tilt [deg]'); ylim([0 1.2*max(1.1*max(tilt),0.2)]);

figure('Name','P1 orbit','Color','w');
plot3(Ya(:,1),Ya(:,2),Ya(:,3),'b','LineWidth',1); grid on; axis equal;
xlabel('x [km]'); ylabel('y [km]'); zlabel('z [km]');
title(sprintf('Orbit (a = 6678 km, e = 0.001, i = 40^o), T = %.1f min', p.T_orb/60));

save('project1_results.mat','p','Ta','Ya','Tb','Yb','ang_b','w_bn','tilt');
fprintf('\nSaved project1_results.mat\n');
