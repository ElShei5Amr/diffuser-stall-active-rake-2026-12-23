%% Programmatic Simulink Model Builder: Diffuser Stall & Active Rake (ARHC)
% Run this script inside MATLAB/Simulink to generate
% 'diffuser_arhc_model.slx' representing the 2-DOF heave-pitch vehicle,
% nonlinear ground-effect diffuser stall map, and ARHC controller.

modelName = 'diffuser_arhc_model';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

%% Solver Configuration
set_param(modelName, 'Solver', 'ode4', 'FixedStep', '0.001', 'StopTime', '10.0');

%% 1. Vehicle 2-DOF Heave & Pitch Integrators
add_block('simulink/Continuous/Integrator', [modelName '/Heave_Vel_dz'], ...
    'InitialCondition', '0', 'Position', [520, 90, 550, 120]);
add_block('simulink/Continuous/Integrator', [modelName '/Heave_Pos_z'], ...
    'InitialCondition', '0', 'Position', [600, 90, 630, 120]);

add_block('simulink/Continuous/Integrator', [modelName '/Pitch_Vel_dtheta'], ...
    'InitialCondition', '0', 'Position', [520, 180, 550, 210]);
add_block('simulink/Continuous/Integrator', [modelName '/Pitch_Angle_theta'], ...
    'InitialCondition', '0', 'Position', [600, 180, 630, 210]);

%% 2. Ground-Effect Diffuser Stall & ARHC Controller Blocks
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/Diffuser_Aero_Map'], 'Position', [180, 80, 320, 150]);
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/ARHC_Controller'], 'Position', [180, 180, 320, 250]);

%% 3. Electro-Hydraulic Actuator Lag
add_block('simulink/Continuous/Transfer Fcn', [modelName '/Actuator_Lag_F'], ...
    'Numerator', '[1]', 'Denominator', '[0.015 1]', 'Position', [370, 195, 440, 235]);

%% 4. Scopes & Outports
add_block('simulink/Sinks/Scope', [modelName '/Heave_Scope'], 'Position', [700, 90, 730, 120]);
add_block('simulink/Sinks/Out1', [modelName '/z_out'], 'Position', [700, 140, 730, 154]);

%% Connect Primary Signal Paths
add_line(modelName, 'Heave_Vel_dz/1', 'Heave_Pos_z/1');
add_line(modelName, 'Pitch_Vel_dtheta/1', 'Pitch_Angle_theta/1');
add_line(modelName, 'ARHC_Controller/1', 'Actuator_Lag_F/1');
add_line(modelName, 'Heave_Pos_z/1', 'Heave_Scope/1');
add_line(modelName, 'Heave_Pos_z/1', 'z_out/1');

save_system(modelName, [modelName '.slx']);
fprintf('Successfully generated Simulink model: %s.slx\n', modelName);
