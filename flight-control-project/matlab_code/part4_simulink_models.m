%% ========================================================================
%  Part 4: Simulink Model Construction
%  Course: Flight Control and Guidance - Final Project
%  Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
%  ========================================================================
%  This script creates Simulink models programmatically for:
%  1. Three-Loop Autopilot
%  2. PN Guidance System
%  ========================================================================

fprintf('=== Part 4: Simulink Model Construction ===\n\n');

%% 4.1 Three-Loop Autopilot Simulink Model
fprintf('Creating Three-Loop Autopilot Simulink Model...\n');

% Create new model
model_name_3loop = 'three_loop_autopilot';
new_system(model_name_3loop);
open_system(model_name_3loop);

% --- Missile Dynamics Subsystem ---
% Add blocks for missile longitudinal dynamics
add_block('simulink/Sources/Step', [model_name_3loop '/az_cmd'], ...
    'Position', [30 100 60 130], ...
    'Time', '0', 'Before', '0', 'After', '1');
set_param([model_name_3loop '/az_cmd'], 'Name', 'a_z Command');

add_block('simulink/Math Operations/Sum', [model_name_3loop '/sum_az'], ...
    'Position', [120 100 140 120], ...
    'Inputs', '+-');
set_param([model_name_3loop '/sum_az'], 'Name', 'Sum_az');

% K_A gain
add_block('simulink/Math Operations/Gain', [model_name_3loop '/KA'], ...
    'Position', [180 95 220 125], ...
    'Gain', '0.003');
set_param([model_name_3loop '/KA'], 'Name', 'K_A');

% Pitch rate command
add_block('simulink/Math Operations/Sum', [model_name_3loop '/sum_q'], ...
    'Position', [280 100 300 120], ...
    'Inputs', '+-');
set_param([model_name_3loop '/sum_q'], 'Name', 'Sum_q');

% Integral controller (omega_i / s)
add_block('simulink/Continuous/Transfer Fcn', [model_name_3loop '/integral_ctrl'], ...
    'Position', [340 95 400 125], ...
    'Numerator', '[15]', 'Denominator', '[1 0]');
set_param([model_name_3loop '/integral_ctrl'], 'Name', '\omega_i / s');

% Rate feedback gain K_R
add_block('simulink/Math Operations/Gain', [model_name_3loop '/KR'], ...
    'Position', [340 150 380 180], ...
    'Gain', '-0.02');
set_param([model_name_3loop '/KR'], 'Name', '-K_R');

% Sum for delta command
add_block('simulink/Math Operations/Sum', [model_name_3loop '/sum_delta'], ...
    'Position', [440 100 460 130], ...
    'Inputs', '++');
set_param([model_name_3loop '/sum_delta'], 'Name', 'Sum_\delta');

% Missile plant (state-space)
Z_alpha  = -1.3853; Z_delta  = -0.63462;
M_alpha  = -333.32; M_q      = -0.80783;
M_delta  = -837.03;
A_alpha  = -942.77; A_delta  = -431.88;

A = [Z_alpha, 1; M_alpha, M_q];
B = [Z_delta; M_delta];
C = [A_alpha, 0; 0, 1];
D = [A_delta; 0];

add_block('simulink/Continuous/State-Space', [model_name_3loop '/missile_plant'], ...
    'Position', [520 85 600 145], ...
    'A', mat2str(A), 'B', mat2str(B), ...
    'C', mat2str(C), 'D', mat2str(D));
set_param([model_name_3loop '/missile_plant'], 'Name', 'Missile Dynamics');

% Demux for outputs
add_block('simulink/Signal Routing/Demux', [model_name_3loop '/demux'], ...
    'Position', [650 85 680 145], ...
    'Outputs', '2');
set_param([model_name_3loop '/demux'], 'Name', 'Demux');

% Scope for az
add_block('simulink/Sinks/Scope', [model_name_3loop '/scope_az'], ...
    'Position', [740 70 770 100]);
set_param([model_name_3loop '/scope_az'], 'Name', 'Scope_a_z');

% Scope for q
add_block('simulink/Sinks/Scope', [model_name_3loop '/scope_q'], ...
    'Position', [740 130 770 160]);
set_param([model_name_3loop '/scope_q'], 'Name', 'Scope_q');

% Connect blocks
add_line(model_name_3loop, 'az_cmd/1', 'sum_az/1');
add_line(model_name_3loop, 'sum_az/1', 'KA/1');
add_line(model_name_3loop, 'KA/1', 'sum_q/1');
add_line(model_name_3loop, 'sum_q/1', 'integral_ctrl/1');
add_line(model_name_3loop, 'integral_ctrl/1', 'sum_delta/1');
add_line(model_name_3loop, 'sum_delta/1', 'missile_plant/1');
add_line(model_name_3loop, 'missile_plant/1', 'demux/1');
add_line(model_name_3loop, 'demux/1', 'scope_az/1');
add_line(model_name_3loop, 'demux/2', 'scope_q/1');

% Feedback connections
% az feedback to sum_az
add_line(model_name_3loop, 'demux/1', 'sum_az/2', 'autorouting', 'on');
% q feedback to sum_q
add_line(model_name_3loop, 'demux/2', 'sum_q/2', 'autorouting', 'on');
% q feedback to -K_R
add_line(model_name_3loop, 'demux/2', 'KR/1', 'autorouting', 'on');
add_line(model_name_3loop, 'KR/1', 'sum_delta/2', 'autorouting', 'on');

% Save model
save_system(model_name_3loop);
fprintf('Three-loop autopilot Simulink model created and saved.\n');

%% 4.2 PN Guidance Simulink Model
fprintf('\nCreating PN Guidance Simulink Model...\n');

model_name_pn = 'pn_guidance';
new_system(model_name_pn);
open_system(model_name_pn);

% Target model (constant velocity with maneuver)
add_block('simulink/Sources/Constant', [model_name_pn '/VT'], ...
    'Position', [30 200 60 220], 'Value', '300');
set_param([model_name_pn '/VT'], 'Name', 'V_T');

add_block('simulink/Sources/Constant', [model_name_pn '/gammaT_dot'], ...
    'Position', [30 250 60 270], 'Value', '0.05');
set_param([model_name_pn '/gammaT_dot'], 'Name', '\gamma_T dot');

% Missile speed
add_block('simulink/Sources/Constant', [model_name_pn '/VM'], ...
    'Position', [30 50 60 70], 'Value', '800');
set_param([model_name_pn '/VM'], 'Name', 'V_M');

% Navigation constant
add_block('simulink/Sources/Constant', [model_name_pn '/N_gain'], ...
    'Position', [30 100 60 120], 'Value', '4');
set_param([model_name_pn '/N_gain'], 'Name', 'N');

% PN gain computation
add_block('simulink/Math Operations/Product', [model_name_pn '/pn_product'], ...
    'Position', [150 80 180 120]);
set_param([model_name_pn '/pn_product'], 'Name', 'N*VM*\sigma_dot');

% Autopilot (1st order lag)
add_block('simulink/Continuous/Transfer Fcn', [model_name_pn '/autopilot'], ...
    'Position', [220 80 300 120], ...
    'Numerator', '[1]', 'Denominator', '[0.1 1]');
set_param([model_name_pn '/autopilot'], 'Name', 'Autopilot (1/\tau s + 1)');

% Scope
add_block('simulink/Sinks/Scope', [model_name_pn '/scope_range'], ...
    'Position', [700 80 730 110]);
set_param([model_name_pn '/scope_range'], 'Name', 'Scope_Range');

save_system(model_name_pn);
fprintf('PN Guidance Simulink model created and saved.\n');

%% 4.3 UAV Path Following Simulink Model
fprintf('\nCreating UAV Path Following Simulink Model...\n');

model_name_uav = 'uav_path_following';
new_system(model_name_uav);
open_system(model_name_uav);

% Waypoint selector
add_block('simulink/Sources/Constant', [model_name_uav '/waypoint_n'], ...
    'Position', [30 50 60 70], 'Value', '500');
set_param([model_name_uav '/waypoint_n'], 'Name', 'Waypoint N');

add_block('simulink/Sources/Constant', [model_name_uav '/waypoint_e'], ...
    'Position', [30 100 60 120], 'Value', '0');
set_param([model_name_uav '/waypoint_e'], 'Name', 'Waypoint E');

% Path following controller
add_block('simulink/Math Operations/Gain', [model_name_uav '/k_path'], ...
    'Position', [200 80 240 110], 'Gain', '0.5');
set_param([model_name_uav '/k_path'], 'Name', 'k_path');

% Course angle command
add_block('simulink/Continuous/Transfer Fcn', [model_name_uav '/course_lag'], ...
    'Position', [300 80 380 120], ...
    'Numerator', '[1]', 'Denominator', '[1.5 1]');
set_param([model_name_uav '/course_lag'], 'Name', 'Course Dynamics');

% UAV kinematics
add_block('simulink/Continuous/Integrator', [model_name_uav '/int_n'], ...
    'Position', [450 60 480 90]);
set_param([model_name_uav '/int_n'], 'Name', 'Integrate N');

add_block('simulink/Continuous/Integrator', [model_name_uav '/int_e'], ...
    'Position', [450 110 480 140]);
set_param([model_name_uav '/int_e'], 'Name', 'Integrate E');

% Scope
add_block('simulink/Sinks/XY Graph', [model_name_uav '/xy_plot'], ...
    'Position', [540 70 580 130]);
set_param([model_name_uav '/xy_plot'], 'Name', 'Path Plot');

save_system(model_name_uav);
fprintf('UAV path following Simulink model created and saved.\n');

fprintf('\n=== Part 4 Complete ===\n');
