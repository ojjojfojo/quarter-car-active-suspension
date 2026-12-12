
%% =========================================================
%  QUARTER CAR ACTIVE SUSPENSION
%  FINAL AUTOMATIC CONNECTION SCRIPT
%  Passive / PID / LQR
%% =========================================================

clc;

%% 1. PROJECT LOCATION

projectRoot = fullfile(getenv('USERPROFILE'), ...
    'Desktop', ...
    'Quarter_Car_Active_Suspension', ...
    'Quarter_Car_Active_Suspension');

model = 'Quarter_Car_Active_Suspension';

modelFile = fullfile(projectRoot, ...
    '02_Simulink_Models', ...
    [model '.slx']);

if ~isfile(modelFile)
    error('Model file not found: %s',modelFile);
end

% Load correct model
if bdIsLoaded(model)

    currentFile = get_param(model,'FileName');

    if ~strcmpi(currentFile,modelFile)
        error(['A different model with the same name is loaded. ' ...
               'Save and close it before continuing.']);
    end

else

    load_system(modelFile);

end

open_system(model);

%% 2. INITIALIZE MODEL PARAMETERS

ms = 300;
mu = 40;

ks = 16000;
cs = 1000;
kt = 190000;

Fmax = 3000;

h = 0.05;
Tb = 0.2;

Tsim = 5;

RelTol = 1e-5;
MaxStep = 0.001;

% Initial PID gains
Kp = 1000;
Ki = 0;
Kd = 100;

% LQR weighting matrices
Q = diag([100000, 10000, 1000, 100]);
R = 0.001;

% LQR state vector:
% x = [zs-zu; zu-zr; vs; vu]

A = [0       0          1       -1;
     0       0          0        1;
    -ks/ms   0        -cs/ms    cs/ms;
     ks/mu  -kt/mu     cs/mu   -cs/mu];

B = [0; 0; 1/ms; -1/mu];

if exist('lqr','file') ~= 2
    error('LQR function not found. Check Control System Toolbox.');
end

K = lqr(A,B,Q,R);

% Make variables available to Simulink
assignin('base','ms',ms);
assignin('base','mu',mu);
assignin('base','ks',ks);
assignin('base','cs',cs);
assignin('base','kt',kt);
assignin('base','Fmax',Fmax);

assignin('base','h',h);
assignin('base','Tb',Tb);
assignin('base','Tsim',Tsim);

assignin('base','Kp',Kp);
assignin('base','Ki',Ki);
assignin('base','Kd',Kd);

assignin('base','Q',Q);
assignin('base','R',R);
assignin('base','A',A);
assignin('base','B',B);
assignin('base','K',K);

fprintf('\nLQR GAIN MATRIX:\n');
disp(K);

%% 3. FIX BLOCK NAMES

% Search all top-level blocks, including variants
topBlocks = find_system(model, ...
    'MatchFilter',@Simulink.match.allVariants, ...
    'SearchDepth',1, ...
    'Type','Block');

% Remove hidden newlines and trailing spaces
for i = 1:length(topBlocks)

    if strcmp(topBlocks{i},model)
        continue;
    end

    oldName = get_param(topBlocks{i},'Name');

    newName = strtrim(regexprep(oldName,'[\r\n\t]',''));

    if ~strcmp(oldName,newName)

        set_param(topBlocks{i},'Name',newName);

        fprintf('RENAMED: <%s> --> <%s>\n', ...
            oldName,newName);

    end

end

% Correct PID subsystem name
oldPID = [model '/PID PID_Controller'];
newPID = [model '/PID_Controller'];

if getSimulinkBlockHandle(oldPID) ~= -1

    if getSimulinkBlockHandle(newPID) ~= -1
        error('Both old and new PID subsystem names exist.');
    end

    set_param(oldPID,'Name','PID_Controller');

end

%% 4. CHECK ALL REQUIRED BLOCKS

requiredBlocks = {
    'Clock'
    'Road_Profile'
    'Road_Scope'

    'Suspension_Deflection'
    'Relative_Velocity'
    'Sprung_Spring'
    'Unsprung_Spring'
    'Sprung_Damper'
    'Unsprung_Damper'
    'Sprung_Force_Sum'
    'Sprung_Mass_Gain'
    'Sprung_Integrator_Velocity'
    'Sprung_Integrator_Displacement'

    'Tire_Deflection'
    'Tire_Force_Unsprung'
    'Tire_Force_Monitor'
    'Unsprung_Force_Sum'
    'Unsprung_Mass_Gain'
    'Unsprung_Integrator_Velocity'
    'Unsprung_Integrator_Displacement'

    'PID_Reference'
    'PID_Error'
    'PID_Controller'
    'PID_Saturation'

    'LQR_Mux'
    'LQR_Gain'
    'LQR_Saturation'

    'Passive_Force'
    'Controller_Index'
    'Controller_Select'

    'Body_Acceleration_Scope'
    'Body_Displacement_Scope'
    'Suspension_Deflection_Scope'
    'Tire_Force_Scope'
    'Actuator_Force_Scope'

    'ToW_Acc'
    'ToW_Body'
    'ToW_Susp'
    'ToW_Tire'
    'ToW_Actuator'
};

topBlocks = find_system(model, ...
    'MatchFilter',@Simulink.match.allVariants, ...
    'SearchDepth',1, ...
    'Type','Block');

actualNames = cell(size(topBlocks));

for i = 1:length(topBlocks)
    actualNames{i} = get_param(topBlocks{i},'Name');
end

fprintf('\n========== BLOCK VALIDATION ==========\n');

missing = {};

for i = 1:length(requiredBlocks)

    if any(strcmp(actualNames,requiredBlocks{i}))

        fprintf('FOUND: %s\n',requiredBlocks{i});

    else

        fprintf(2,'MISSING: %s\n',requiredBlocks{i});
        missing{end+1} = requiredBlocks{i};

    end

end

if ~isempty(missing)
    error('Missing blocks detected. No connections were changed.');
end

fprintf('\nALL BLOCKS FOUND SUCCESSFULLY!\n');

%% 5. CONFIGURE SUM BLOCKS

set_param([model '/Suspension_Deflection'], ...
    'Inputs','+-');

set_param([model '/Relative_Velocity'], ...
    'Inputs','+-');

set_param([model '/Sprung_Force_Sum'], ...
    'Inputs','+++');

set_param([model '/Tire_Deflection'], ...
    'Inputs','+-');

set_param([model '/Unsprung_Force_Sum'], ...
    'Inputs','+++-');

set_param([model '/PID_Error'], ...
    'Inputs','+-');

%% 6. CONFIGURE MECHANICAL GAINS

set_param([model '/Sprung_Spring'], ...
    'Gain','-ks');

set_param([model '/Unsprung_Spring'], ...
    'Gain','ks');

set_param([model '/Sprung_Damper'], ...
    'Gain','-cs');

set_param([model '/Unsprung_Damper'], ...
    'Gain','cs');

set_param([model '/Sprung_Mass_Gain'], ...
    'Gain','1/ms');

set_param([model '/Unsprung_Mass_Gain'], ...
    'Gain','1/mu');

set_param([model '/Tire_Force_Unsprung'], ...
    'Gain','-kt');

set_param([model '/Tire_Force_Monitor'], ...
    'Gain','kt');

%% 7. CONFIGURE INTEGRATORS

integrators = {
    'Sprung_Integrator_Velocity'
    'Sprung_Integrator_Displacement'
    'Unsprung_Integrator_Velocity'
    'Unsprung_Integrator_Displacement'
};

for i = 1:length(integrators)

    set_param([model '/' integrators{i}], ...
        'InitialCondition','0');

end

%% 8. CONFIGURE PID CONTROLLER

set_param([model '/PID_Reference'], ...
    'Value','0');

set_param([model '/PID_Saturation'], ...
    'UpperLimit','3000', ...
    'LowerLimit','-3000');

%% 9. CONFIGURE LQR CONTROLLER

set_param([model '/LQR_Mux'], ...
    'Inputs','4');

set_param([model '/LQR_Gain'], ...
    'Gain','-K', ...
    'Multiplication','Matrix(K*u)');

set_param([model '/LQR_Saturation'], ...
    'UpperLimit','3000', ...
    'LowerLimit','-3000');

%% 10. CONFIGURE CONTROLLER SELECTOR

set_param([model '/Passive_Force'], ...
    'Value','0');

set_param([model '/Controller_Index'], ...
    'Value','1');

set_param([model '/Controller_Select'], ...
    'Inputs','3', ...
    'DataPortOrder','One-based contiguous');

%% 11. CONFIGURE DATA LOGGING

logging = {
    'ToW_Acc',      'acc_body'
    'ToW_Body',     'body_disp'
    'ToW_Susp',     'susp_def'
    'ToW_Tire',     'tire_force'
    'ToW_Actuator', 'act_force'
};

for i = 1:size(logging,1)

    block = [model '/' logging{i,1}];

    set_param(block, ...
        'VariableName',logging{i,2}, ...
        'SaveFormat','Timeseries');

end

%% 12. CONFIGURE SOLVER

set_param(model, ...
    'StartTime','0', ...
    'StopTime','5', ...
    'SolverType','Variable-step', ...
    'Solver','ode45', ...
    'RelTol','1e-5', ...
    'MaxStep','0.001');

%% 13. DEFINE ALL CONNECTIONS

connections = {

% ROAD INPUT
'Clock/1', 'Road_Profile/1';
'Road_Profile/1', 'Road_Scope/1';
'Road_Profile/1', 'Tire_Deflection/2';

% SUSPENSION DISPLACEMENT
'Sprung_Integrator_Displacement/1', ...
    'Suspension_Deflection/1';

'Unsprung_Integrator_Displacement/1', ...
    'Suspension_Deflection/2';

'Suspension_Deflection/1', 'Sprung_Spring/1';
'Suspension_Deflection/1', 'Unsprung_Spring/1';
'Suspension_Deflection/1', 'LQR_Mux/1';

% SUSPENSION VELOCITY
'Sprung_Integrator_Velocity/1', 'Relative_Velocity/1';
'Unsprung_Integrator_Velocity/1', 'Relative_Velocity/2';

'Relative_Velocity/1', 'Sprung_Damper/1';
'Relative_Velocity/1', 'Unsprung_Damper/1';

% SPRUNG MASS FORCE
'Sprung_Spring/1', 'Sprung_Force_Sum/1';
'Sprung_Damper/1', 'Sprung_Force_Sum/2';
'Controller_Select/1', 'Sprung_Force_Sum/3';

'Sprung_Force_Sum/1', 'Sprung_Mass_Gain/1';
'Sprung_Mass_Gain/1', 'Sprung_Integrator_Velocity/1';

'Sprung_Integrator_Velocity/1', ...
    'Sprung_Integrator_Displacement/1';

% UNSPRUNG MASS FORCE
'Unsprung_Spring/1', 'Unsprung_Force_Sum/1';
'Unsprung_Damper/1', 'Unsprung_Force_Sum/2';
'Tire_Force_Unsprung/1', 'Unsprung_Force_Sum/3';
'Controller_Select/1', 'Unsprung_Force_Sum/4';

'Unsprung_Force_Sum/1', 'Unsprung_Mass_Gain/1';
'Unsprung_Mass_Gain/1', 'Unsprung_Integrator_Velocity/1';

'Unsprung_Integrator_Velocity/1', ...
    'Unsprung_Integrator_Displacement/1';

% TIRE DEFLECTION
'Unsprung_Integrator_Displacement/1', ...
    'Tire_Deflection/1';

'Tire_Deflection/1', 'Tire_Force_Unsprung/1';
'Tire_Deflection/1', 'Tire_Force_Monitor/1';
'Tire_Deflection/1', 'LQR_Mux/2';

% PID CONTROLLER
'PID_Reference/1', 'PID_Error/1';
'Sprung_Integrator_Velocity/1', 'PID_Error/2';

'PID_Error/1', 'PID_Controller/1';
'PID_Controller/1', 'PID_Saturation/1';

% LQR CONTROLLER
'Sprung_Integrator_Velocity/1', 'LQR_Mux/3';
'Unsprung_Integrator_Velocity/1', 'LQR_Mux/4';

'LQR_Mux/1', 'LQR_Gain/1';
'LQR_Gain/1', 'LQR_Saturation/1';

% MULTIPORT SWITCH
'Controller_Index/1', 'Controller_Select/1';
'Passive_Force/1', 'Controller_Select/2';
'PID_Saturation/1', 'Controller_Select/3';
'LQR_Saturation/1', 'Controller_Select/4';

% BODY ACCELERATION
'Sprung_Mass_Gain/1', 'Body_Acceleration_Scope/1';
'Sprung_Mass_Gain/1', 'ToW_Acc/1';

% BODY DISPLACEMENT
'Sprung_Integrator_Displacement/1', ...
    'Body_Displacement_Scope/1';

'Sprung_Integrator_Displacement/1', 'ToW_Body/1';

% SUSPENSION DEFLECTION
'Suspension_Deflection/1', ...
    'Suspension_Deflection_Scope/1';

'Suspension_Deflection/1', 'ToW_Susp/1';

% DYNAMIC TIRE FORCE
'Tire_Force_Monitor/1', 'Tire_Force_Scope/1';
'Tire_Force_Monitor/1', 'ToW_Tire/1';

% ACTUATOR FORCE
'Controller_Select/1', 'Actuator_Force_Scope/1';
'Controller_Select/1', 'ToW_Actuator/1';

};

%% 14. CHECK PORT AVAILABILITY BEFORE WIRING

fprintf('\n========== PORT VALIDATION ==========\n');

for i = 1:size(connections,1)

    source = connections{i,1};
    destination = connections{i,2};

    s = find(source=='/',1,'last');
    d = find(destination=='/',1,'last');

    sourceBlock = source(1:s-1);
    sourcePort = str2double(source(s+1:end));

    destinationBlock = destination(1:d-1);
    destinationPort = str2double(destination(d+1:end));

    srcHandles = get_param( ...
        [model '/' sourceBlock],'PortHandles');

    dstHandles = get_param( ...
        [model '/' destinationBlock],'PortHandles');

    if sourcePort < 1 || sourcePort > numel(srcHandles.Outport)

        error('Invalid output port: %s',source);

    end

    if destinationPort < 1 || ...
            destinationPort > numel(dstHandles.Inport)

        error('Invalid input port: %s',destination);

    end

end

fprintf('All connection ports are available!\n');

%% 15. CLEAR OLD TOP-LEVEL CONNECTIONS

% Preserve internal subsystem wiring.
% Only remove lines on the main model canvas.

oldLines = find_system(model, ...
    'FindAll','on', ...
    'SearchDepth',1, ...
    'Type','line');

if ~isempty(oldLines)

    delete_line(oldLines);

    fprintf('\nPrevious top-level connections cleared.\n');

end

%% 16. CONNECT ALL BLOCKS

fprintf('\n========== CONNECTING BLOCKS ==========\n');

for i = 1:size(connections,1)

    source = connections{i,1};
    destination = connections{i,2};

    try

        add_line(model,source,destination, ...
            'autorouting','on');

        fprintf('CONNECTED: %-40s --> %s\n', ...
            source,destination);

    catch ME

        fprintf(2,'\nCONNECTION ERROR:\n');
        fprintf(2,'%s --> %s\n',source,destination);
        fprintf(2,'%s\n',ME.message);

        save_system(model);

        rethrow(ME);

    end

end

%% 17. SAVE THE COMPLETE MODEL

save_system(model);

fprintf('\n============================================\n');
fprintf('QUARTER CAR MODEL CONNECTIONS COMPLETED!\n');
fprintf('MODEL SAVED SUCCESSFULLY.\n');
fprintf('============================================\n');

fprintf('\nCURRENT CONTROLLER SELECTION:\n');
fprintf('1 = PASSIVE\n');
fprintf('2 = PID\n');
fprintf('3 = LQR\n');

fprintf('\nCURRENT SELECTION: PASSIVE\n');
fprintf('SIMULATION TIME: %.2f seconds\n',Tsim);

fprintf('\nNEXT STEP: RUN PASSIVE SIMULATION.\n');
