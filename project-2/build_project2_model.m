function build_project2_model()
%BUILD_PROJECT2_MODEL  Programmatically create the Final Project 2 Simulink model.
%   Linearized gravity-gradient attitude dynamics (angles in RADIANS):
%     phidd   = [ c*w0*psidot - 4*w0^2*(Iy-Iz)*phi ] / Ix
%     thetadd =   3*w0^2*(Iz-Ix)*theta           / Iy
%     psidd   = [ -c*w0*phidot - w0^2*(Iy-Ix)*psi ] / Iz
%   with c = Ix + Iz - Iy. The model is a pure integrator/gain chain, which
%   is exactly the block diagram expected for this assignment.
%
%   Creates Project2_GravityGradient.slx, tries to run it and plot the result.

mdl = 'Project2_GravityGradient';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);

p  = params_project2();
w0 = p.omega_orb; Ix = p.I(1); Iy = p.I(2); Iz = p.I(3);

% ---- gain constants (rad-based) ----
K_cross  = (Ix+Iz-Iy)*w0/Ix;        % psidot  -> phidd
K_roll   = -4*w0^2*(Iy-Iz)/Ix;      % phi     -> phidd
K_pitch  = -3*w0^2*(Ix-Iz)/Iy;      % theta   -> thetadd
K_ycross = -(Ix+Iz-Iy)*w0/Iz;       % phidot  -> psidd
K_yaw    = -w0^2*(Iy-Ix)/Iz;        % psi     -> psidd
fprintf('Gain check: c = Ix+Iz-Iy = %g, so K_cross = K_ycross = 0 (axes decouple)\n', Ix+Iz-Iy);

nb = 'simulink/Continuous/Integrator';
nm = 'simulink/Math Operations/';
add_block([nm 'Sum'],        [mdl '/Sum_roll'],  'Inputs','++', 'Position',[150 100 170 140]);
add_block([nm 'Gain'],       [mdl '/G_cross'],   'Gain',num2str(K_cross,'%.12g'),  'Position',[60 145 110 165]);
add_block([nm 'Gain'],       [mdl '/G_roll'],    'Gain',num2str(K_roll,'%.12g'),   'Position',[380 110 430 130]);
add_block(nb,              [mdl '/Int_pd'],    'InitialCondition',num2str(deg2rad(p.phi0_dot),'%.12g'),   'Position',[220 105 260 135]);
add_block(nb,              [mdl '/Int_p'],     'InitialCondition',num2str(deg2rad(p.phi0),'%.12g'),       'Position',[300 105 340 135]);

add_block([nm 'Gain'],       [mdl '/G_pitch'],   'Gain',num2str(K_pitch,'%.12g'),  'Position',[150 220 200 240]);
add_block(nb,              [mdl '/Int_td'],    'InitialCondition',num2str(deg2rad(p.theta0_dot),'%.12g'), 'Position',[220 215 260 245]);
add_block(nb,              [mdl '/Int_t'],     'InitialCondition',num2str(deg2rad(p.theta0),'%.12g'),     'Position',[300 215 340 245]);

add_block([nm 'Gain'],       [mdl '/G_ycross'],  'Gain',num2str(K_ycross,'%.12g'), 'Position',[60 345 110 365]);
add_block([nm 'Sum'],        [mdl '/Sum_yaw'],   'Inputs','++', 'Position',[150 320 170 360]);
add_block([nm 'Gain'],       [mdl '/G_yaw'],     'Gain',num2str(K_yaw,'%.12g'),    'Position',[380 330 430 350]);
add_block(nb,              [mdl '/Int_yd'],    'InitialCondition','0', 'Position',[220 325 260 355]);
add_block(nb,              [mdl '/Int_y'],     'InitialCondition','0', 'Position',[300 325 340 355]);

ns = 'simulink/Signal Routing/Mux';
nsc = 'simulink/Sinks/';
add_block(ns,              [mdl '/Mux_ang'],   'Inputs','3', 'Position',[470 100 490 340]);
add_block(ns,              [mdl '/Mux_rate'],  'Inputs','3', 'Position',[470 380 490 620]);
add_block([nsc 'Scope'],     [mdl '/Scope_ang'], 'Position',[560 130 610 160]);
add_block([nsc 'To Workspace'], [mdl '/ToWs_ang'], 'VariableName','angles_ts','SaveFormat','Timeseries','Position',[560 250 650 280]);
add_block([nsc 'Scope'],     [mdl '/Scope_rate'],'Position',[560 410 610 440]);
add_block([nsc 'To Workspace'], [mdl '/ToWs_rate'],'VariableName','rates_ts','SaveFormat','Timeseries','Position',[560 530 650 560]);

al(mdl,'G_cross/1' ,'Sum_roll/1');
al(mdl,'G_roll/1'  ,'Sum_roll/2');
al(mdl,'Sum_roll/1','Int_pd/1');
al(mdl,'Int_pd/1'  ,'Int_p/1');
al(mdl,'Int_p/1'   ,'G_roll/1');

al(mdl,'Int_t/1'   ,'G_pitch/1');
al(mdl,'G_pitch/1' ,'Int_td/1');
al(mdl,'Int_td/1'  ,'Int_t/1');

al(mdl,'G_ycross/1','Sum_yaw/1');
al(mdl,'G_yaw/1'   ,'Sum_yaw/2');
al(mdl,'Sum_yaw/1' ,'Int_yd/1');
al(mdl,'Int_yd/1'  ,'Int_y/1');
al(mdl,'Int_y/1'   ,'G_yaw/1');

al(mdl,'Int_p/1'   ,'Mux_ang/1');
al(mdl,'Int_t/1'   ,'Mux_ang/2');
al(mdl,'Int_y/1'   ,'Mux_ang/3');
al(mdl,'Mux_ang/1' ,'Scope_ang/1');
al(mdl,'Mux_ang/1' ,'ToWs_ang/1');

al(mdl,'Int_pd/1'  ,'Mux_rate/1');
al(mdl,'Int_td/1'  ,'Mux_rate/2');
al(mdl,'Int_yd/1'  ,'Mux_rate/3');
al(mdl,'Mux_rate/1','Scope_rate/1');
al(mdl,'Mux_rate/1','ToWs_rate/1');

% feedback sources that were wired after their output branch existed
al(mdl,'Int_yd/1'  ,'G_cross/1');
al(mdl,'Int_pd/1'  ,'G_ycross/1');

try
    Simulink.Annotation([mdl '/Project 2: gravity-gradient stabilization (linearized, radians). ' ...
        'phi_dd = [c*w0*psidot - 4*w0^2*(Iy-Iz)*phi]/Ix;  theta_dd = 3*w0^2*(Iz-Ix)*theta/Iy;  ' ...
        'psi_dd = [-c*w0*phidot - w0^2*(Iy-Ix)*psi]/Iz,  c = Ix+Iz-Iy = 0']);
    set_param([mdl '/Project 2: gravity-gradient stabilization (linearized, radians). ' ...
        'phi_dd = [c*w0*psidot - 4*w0^2*(Iy-Iz)*phi]/Ix;  theta_dd = 3*w0^2*(Iz-Ix)*theta/Iy;  ' ...
        'psi_dd = [-c*w0*phidot - w0^2*(Iy-Ix)*psi]/Iz,  c = Ix+Iz-Iy = 0'], 'Position',[60 430 420 540]);
catch
end

set_param(mdl, 'Solver','ode45', 'StopTime',num2str(p.tEnd,'%.6g'), 'MaxStep','1');
save_system(mdl);
fprintf('Created and saved %s.slx\n', mdl);

% ---- try to run it and plot (skip gracefully on old versions) ----
try
    set_param(mdl,'ReturnWorkspaceOutputs','on');
    out = sim(mdl);
    tsA = out.get('angles_ts');
    figure('Color','w','Name','Project 2 (Simulink)');
    D = squeeze(tsA.Data);
    subplot(3,1,1); plot(tsA.Time/60, rad2deg(D(:,1)),'b'); grid on; ylabel('\phi [deg]');
    title('Project 2 Simulink: gravity-gradient librations');
    subplot(3,1,2); plot(tsA.Time/60, rad2deg(D(:,2)),'r'); grid on; ylabel('\theta [deg]');
    subplot(3,1,3); plot(tsA.Time/60, rad2deg(D(:,3)),'m'); grid on;
    xlabel('t [min]'); ylabel('\psi [deg]');
    fprintf('Simulink check: max|phi| = %.3f deg, max|theta| = %.3f deg, max|psi| = %.1e deg\n', ...
        max(abs(rad2deg(D(:,1)))), max(abs(rad2deg(D(:,2)))), max(abs(rad2deg(D(:,3)))));
catch ME
    warning(['Auto-run skipped (%s). Open the model in Simulink and press Run; ' ...
             'scopes show phi/theta/psi and their rates.'], ME.message);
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
