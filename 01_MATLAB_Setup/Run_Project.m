
%% QUARTER CAR PROJECT STARTUP

clc;

% Locate project directory
scriptPath = mfilename('fullpath');
setupFolder = fileparts(scriptPath);
projectRoot = fileparts(setupFolder);

% Add MATLAB scripts folder
addpath(setupFolder);

% Load parameters
run(fullfile(setupFolder,'Parameters.m'));

% Define model
model = 'Quarter_Car_Active_Suspension';

modelFile = fullfile(projectRoot, ...
    '02_Simulink_Models',[model '.slx']);

% Open model
load_system(modelFile);

% Configure simulation
set_param(model, ...
    'StartTime','0', ...
    'StopTime',num2str(Tsim), ...
    'SolverType','Variable-step', ...
    'Solver','ode45', ...
    'RelTol',num2str(RelTol), ...
    'MaxStep',num2str(MaxStep));

% Open model window
open_system(model);

disp('Quarter Car Project is ready!');
disp('Select controller 1, 2 or 3.');
