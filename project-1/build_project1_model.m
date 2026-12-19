function build_project1_model()
%BUILD_PROJECT1_MODEL  Programmatically create the Final Project 1 Simulink model.
%   Implements the project sheet with primitive blocks (angles in RADIANS):
%     * Orbit subsystem:  m*rddot = F, F = -mu*m*r/|r|^3  (two-body gravity)
%     * Attitude: Euler equations for a rigid body, M = 0 (free spin):
%         wxdot = -(Iz-Iy)/Ix * wy*wz
%         wydot = -(Ix-Iz)/Iy * wz*wx
%         wzdot = -(Iy-Ix)/Iz * wx*wy
%     * Linearized kinematics about the orbit frame:
%         phidot   = wx + w0*psi
%         thetadot = wy + w0
%         psidot   = wz - w0*phi
%   Creates Project1_SpinStabilized.slx, tries to run it and plot results.

mdl = 'Project1_SpinStabilized';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);

p = params_project1();
mu = p.mu;
r0 = orbital_elements_to_state(p.a,p.e,p.inc,p.raan,p.argp,p.nu0,p.mu);
Ix = p.I(1); Iy = p.I(2); Iz = p.I(3);
w0 = p.omega_orb;

Gwx = -(Iz-Iy)/Ix;   % = 0 here (Iy = Iz)
Gwy = -(Ix-Iz)/Iy;   % = -4
Gwz = -(Iy-Ix)/Iz;   % = +4

nc = 'simulink/Sources/Constant';
nb = 'simulink/Continuous/Integrator';
nm = 'simulink/Math Operations/';

% ---------------- orbit blocks ----------------
add_block(nc, [mdl '/mu_neg'], 'Value',num2str(-mu,'%.12g'), 'Position',[30 60 90 85]);
add_block(nb, [mdl '/irx'], 'InitialCondition',num2str(r0(1),'%.12g'), 'Position',[330 40 370 70]);
add_block(nb, [mdl '/iry'], 'InitialCondition',num2str(r0(2),'%.12g'), 'Position',[330 90 370 120]);
add_block(nb, [mdl '/irz'], 'InitialCondition',num2str(r0(3),'%.12g'), 'Position',[330 140 370 170]);
add_block(nb, [mdl '/ivx'], 'InitialCondition',num2str(r0(4),'%.12g'), 'Position',[240 40 280 70]);
add_block(nb, [mdl '/ivy'], 'InitialCondition',num2str(r0(5),'%.12g'), 'Position',[240 90 280 120]);
add_block(nb, [mdl '/ivz'], 'InitialCondition',num2str(r0(6),'%.12g'), 'Position',[240 140 280 170]);
add_block([nm 'Product'], [mdl '/Pxx'], 'Position',[100 30 125 55]);
add_block([nm 'Product'], [mdl '/Pyy'], 'Position',[100 70 125 95]);
add_block([nm 'Product'], [mdl '/Pzz'], 'Position',[100 110 125 135]);
add_block([nm 'Sum'],     [mdl '/Sum_r2'], 'Inputs','+++', 'Position',[150 55 170 115]);
add_block([nm 'Math Function'], [mdl '/MF_sqrt'], 'Function','sqrt', 'Position',[190 75 230 100]);
add_block([nm 'Product'], [mdl '/P_r3'], 'Position',[250 75 275 100]);
add_block([nm 'Divide'],  [mdl '/Div_g'], 'Inputs','*/', 'Position',[300 80 325 110]);
add_block([nm 'Product'], [mdl '/P_gx'], 'Position',[380 40 405 65]);
add_block([nm 'Product'], [mdl '/P_gy'], 'Position',[380 90 405 115]);
add_block([nm 'Product'], [mdl '/P_gz'], 'Position',[380 140 405 165]);

% ---------------- Euler equations (M = 0) ----------------
add_block(nb, [mdl '/Iwx'], 'InitialCondition',num2str(p.w0(1),'%.12g'), 'Position',[620 250 660 280]);
add_block(nb, [mdl '/Iwy'], 'InitialCondition',num2str(p.w0(2),'%.12g'), 'Position',[620 310 660 340]);
add_block(nb, [mdl '/Iwz'], 'InitialCondition',num2str(p.w0(3),'%.12g'), 'Position',[620 370 660 400]);
add_block([nm 'Product'], [mdl '/P_wyz'], 'Position',[520 250 545 275]);
add_block([nm 'Product'], [mdl '/P_wzx'], 'Position',[520 310 545 335]);
add_block([nm 'Product'], [mdl '/P_wxy'], 'Position',[520 370 545 395]);
add_block([nm 'Gain'],    [mdl '/G_wx'], 'Gain',num2str(Gwx,'%.12g'), 'Position',[560 250 590 270]);
add_block([nm 'Gain'],    [mdl '/G_wy'], 'Gain',num2str(Gwy,'%.12g'), 'Position',[560 310 590 330]);
add_block([nm 'Gain'],    [mdl '/G_wz'], 'Gain',num2str(Gwz,'%.12g'), 'Position',[560 370 590 390]);

% ---------------- linearized kinematics ----------------
ns = 'simulink/Math Operations/Sum';
add_block([nm 'Gain'],    [mdl '/G_psi'], 'Gain',num2str(w0,'%.12g'),  'Position',[720 430 760 450]);
add_block(ns,           [mdl '/Sum_phi'], 'Inputs','++', 'Position',[780 250 800 290]);
add_block(nb,           [mdl '/Int_phi'], 'InitialCondition','0', 'Position',[830 255 870 285]);
add_block(nc,           [mdl '/w0_const'], 'Value',num2str(w0,'%.12g'), 'Position',[720 470 780 495]);
add_block(ns,           [mdl '/Sum_theta'], 'Inputs','++', 'Position',[780 310 800 350]);
add_block(nb,           [mdl '/Int_theta'], 'InitialCondition','0', 'Position',[830 315 870 345]);
add_block([nm 'Gain'],    [mdl '/G_phi'], 'Gain',num2str(-w0,'%.12g'), 'Position',[720 510 760 530]);
add_block(ns,           [mdl '/Sum_psi'], 'Inputs','++', 'Position',[780 370 800 410]);
add_block(nb,           [mdl '/Int_psi'], 'InitialCondition','0', 'Position',[830 375 870 405]);

% ---------------- sinks ----------------
nsw = 'simulink/Sinks/';
nmx = 'simulink/Signal Routing/Mux';
add_block(nmx,            [mdl '/Mux_w'],   'Inputs','3', 'Position',[920 250 940 380]);
add_block(nmx,            [mdl '/Mux_ang'], 'Inputs','3', 'Position',[920 420 940 550]);
add_block([nsw 'Scope'],    [mdl '/Scope_rates'],  'Position',[1010 260 1060 290]);
add_block([nsw 'To Workspace'], [mdl '/ToWs_rate'],'VariableName','rates_ts','SaveFormat','Timeseries','Position',[1010 320 1100 350]);
add_block([nsw 'Scope'],    [mdl '/Scope_angles'], 'Position',[1010 430 1060 460]);
add_block([nsw 'To Workspace'], [mdl '/ToWs_ang'], 'VariableName','angles_ts','SaveFormat','Timeseries','Position',[1010 490 1100 520]);
add_block([nsw 'XY Graph'], [mdl '/XY_orbit'], 'Position',[450 180 510 230]);

% ---------------- lines: orbit ----------------
al(mdl,'irx/1','Pxx/1'); al(mdl,'irx/1','Pxx/2');
al(mdl,'iry/1','Pyy/1'); al(mdl,'iry/1','Pyy/2');
al(mdl,'irz/1','Pzz/1'); al(mdl,'irz/1','Pzz/2');
al(mdl,'Pxx/1','Sum_r2/1'); al(mdl,'Pyy/1','Sum_r2/2'); al(mdl,'Pzz/1','Sum_r2/3');
al(mdl,'Sum_r2/1','MF_sqrt/1');
al(mdl,'MF_sqrt/1','P_r3/1'); al(mdl,'Sum_r2/1','P_r3/2');
al(mdl,'mu_neg/1','Div_g/1'); al(mdl,'P_r3/1','Div_g/2');
al(mdl,'Div_g/1','P_gx/1'); al(mdl,'irx/1','P_gx/2');
al(mdl,'Div_g/1','P_gy/1'); al(mdl,'iry/1','P_gy/2');
al(mdl,'Div_g/1','P_gz/1'); al(mdl,'irz/1','P_gz/2');
al(mdl,'P_gx/1','ivx/1');
al(mdl,'P_gy/1','ivy/1');
al(mdl,'P_gz/1','ivz/1');
al(mdl,'ivx/1','irx/1');
al(mdl,'ivy/1','iry/1');
al(mdl,'ivz/1','irz/1');
al(mdl,'irx/1','XY_orbit/1'); al(mdl,'iry/1','XY_orbit/2');   % orbit x-y projection

% ---------------- lines: Euler equations ----------------
al(mdl,'Iwy/1','P_wyz/1'); al(mdl,'Iwz/1','P_wyz/2');
al(mdl,'P_wyz/1','G_wx/1'); al(mdl,'G_wx/1','Iwx/1');
al(mdl,'Iwz/1','P_wzx/1'); al(mdl,'Iwx/1','P_wzx/2');
al(mdl,'P_wzx/1','G_wy/1'); al(mdl,'G_wy/1','Iwy/1');
al(mdl,'Iwx/1','P_wxy/1'); al(mdl,'Iwy/1','P_wxy/2');
al(mdl,'P_wxy/1','G_wz/1'); al(mdl,'G_wz/1','Iwz/1');

% ---------------- lines: kinematics ----------------
al(mdl,'Iwx/1','Sum_phi/1');   al(mdl,'G_psi/1','Sum_phi/2');
al(mdl,'Sum_phi/1','Int_phi/1');
al(mdl,'Iwy/1','Sum_theta/1'); al(mdl,'w0_const/1','Sum_theta/2');
al(mdl,'Sum_theta/1','Int_theta/1');
al(mdl,'Iwz/1','Sum_psi/1');   al(mdl,'G_phi/1','Sum_psi/2');
al(mdl,'Sum_psi/1','Int_psi/1');
al(mdl,'Int_psi/1','G_psi/1');
al(mdl,'Int_phi/1','G_phi/1');

% ---------------- lines: sinks ----------------
al(mdl,'Iwx/1','Mux_w/1'); al(mdl,'Iwy/1','Mux_w/2'); al(mdl,'Iwz/1','Mux_w/3');
al(mdl,'Mux_w/1','Scope_rates/1'); al(mdl,'Mux_w/1','ToWs_rate/1');
al(mdl,'Int_phi/1','Mux_ang/1'); al(mdl,'Int_theta/1','Mux_ang/2'); al(mdl,'Int_psi/1','Mux_ang/3');
al(mdl,'Mux_ang/1','Scope_angles/1'); al(mdl,'Mux_ang/1','ToWs_ang/1');

try
    Simulink.Annotation([mdl '/Project 1: spin-stabilized satellite. Orbit: m*rddot = -mu*m*r/|r|^3. ' ...
        'Euler equations (M=0): wxdot = -(Iz-Iy)/Ix*wy*wz, wydot = -(Ix-Iz)/Iy*wz*wx, wzdot = -(Iy-Ix)/Iz*wx*wy. ' ...
        'Linearized kinematics: phidot = wx + w0*psi, thetadot = wy + w0, psidot = wz - w0*phi (rad).']);
catch
end

set_param(mdl, 'Solver','ode45', 'StopTime',num2str(p.tEnd,'%.6g'), 'MaxStep','1');
save_system(mdl);
fprintf('Created and saved %s.slx\n', mdl);

% ---- try to run and plot ----
try
    set_param(mdl,'ReturnWorkspaceOutputs','on');
    out = sim(mdl);
    tsR = out.get('rates_ts');  tsA = out.get('angles_ts');
    WR = rad2deg(squeeze(tsR.Data));  DA = mod(rad2deg(squeeze(tsA.Data))+180,360)-180;
    figure('Color','w','Name','Project 1 (Simulink)');
    subplot(2,1,1); plot(tsR.Time/60, WR(:,1),'b'); grid on;
    ylabel('\omega_x [deg/s]'); title('Project 1 Simulink: body rates');
    subplot(2,1,2); k = tsR.Time <= 150;
    plot(tsR.Time(k), WR(k,2),'r', tsR.Time(k), WR(k,3),'b'); grid on;
    xlabel('t [min]'); ylabel('\omega_y,\omega_z [deg/s]');
    legend('\omega_y','\omega_z','Location','eastoutside');
    figure('Color','w','Name','Project 1 angles (Simulink)');
    subplot(3,1,1); plot(tsA.Time/60, DA(:,1),'b'); grid on; ylabel('\phi [deg]');
    title('Euler angles vs orbit frame (wrapped)');
    subplot(3,1,2); plot(tsA.Time/60, DA(:,2),'r'); grid on; ylabel('\theta [deg]');
    subplot(3,1,3); plot(tsA.Time/60, DA(:,3),'m'); grid on; xlabel('t [min]'); ylabel('\psi [deg]');
    fprintf(['Simulink check: wx = %.4f deg/s (constant); nutation |wy|,|wz| max = %.4f deg/s ' ...
             '(expected 0.0141)\n'], mean(WR(:,1)), max(abs(WR(:,2:3)),[],1));
catch ME
    warning(['Auto-run skipped (%s). Open the model in Simulink and press Run; ' ...
             'the XYZ Graph shows the orbit, scopes show rates and angles.'], ME.message);
end
end

function al(mdl, src, dst)
%AL add_line with autorouting, falling back silently on old MATLAB versions.
try
    add_line(mdl, src, dst, 'autorouting','smart');
catch
    add_line(mdl, src, dst);
end
end
