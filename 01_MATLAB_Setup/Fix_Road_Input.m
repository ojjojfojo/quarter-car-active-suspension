
%% ============================================
% FIX QUARTER CAR ROAD DISTURBANCE
% Bypass faulty Clock and Road_Profile subsystems
%% ============================================

clc;

model = 'Quarter_Car_Active_Suspension';

%% 1. OPEN THE CORRECT MODEL

projectRoot = fullfile(getenv('USERPROFILE'), ...
    'Desktop', ...
    'Quarter_Car_Active_Suspension', ...
    'Quarter_Car_Active_Suspension');

modelFile = fullfile(projectRoot, ...
    '02_Simulink_Models', ...
    [model '.slx']);

if ~bdIsLoaded(model)
    load_system(modelFile);
end

open_system(model);

%% 2. GENERATE ROAD DISTURBANCE

h = 0.05;
Tb = 0.2;
Tsim = 5;
dt = 0.001;

tRoad = (0:dt:Tsim)';

zr = zeros(size(tRoad));

bumpIndex = tRoad <= Tb;

zr(bumpIndex) = h*sin(pi*tRoad(bumpIndex)/Tb);

% Create a MATLAB timeseries
road_ts = timeseries(zr,tRoad);

% Make available to Simulink
assignin('base','road_ts',road_ts);

fprintf('Road disturbance generated.\n');
fprintf('Maximum road height = %.4f m\n',max(zr));
fprintf('Total samples = %d\n',length(tRoad));

%% 3. CREATE FROM WORKSPACE BLOCK

fromBlock = [model '/Road_Input_From_Workspace'];

if getSimulinkBlockHandle(fromBlock) == -1

    add_block('simulink/Sources/From Workspace', ...
        fromBlock, ...
        'Position',[350 40 490 80]);

end

set_param(fromBlock, ...
    'VariableName','road_ts', ...
    'SampleTime','0', ...
    'Interpolate','on', ...
    'OutputAfterFinalValue','Holding final value');

%% 4. CREATE ROAD LOGGING BLOCK IF NEEDED

roadLogger = [model '/ToW_Road'];

if getSimulinkBlockHandle(roadLogger) == -1

    add_block('simulink/Sinks/To Workspace', ...
        roadLogger, ...
        'Position',[850 40 980 80]);

end

set_param(roadLogger, ...
    'VariableName','road_signal', ...
    'SaveFormat','Timeseries');

%% 5. REMOVE OLD ROAD CONNECTIONS
% Disconnect only the inputs that need the new road source.

destinations = {
    'Tire_Deflection', 2
    'Road_Scope', 1
    'ToW_Road', 1
};

for i = 1:size(destinations,1)

    blockPath = [model '/' destinations{i,1}];

    ports = get_param(blockPath,'PortHandles');

    inputHandle = ports.Inport(destinations{i,2});

    oldLine = get_param(inputHandle,'Line');

    if oldLine ~= -1
        delete_line(oldLine);
    end

end

%% 6. CONNECT THE NEW ROAD SOURCE

add_line(model, ...
    'Road_Input_From_Workspace/1', ...
    'Tire_Deflection/2', ...
    'autorouting','on');

add_line(model, ...
    'Road_Input_From_Workspace/1', ...
    'Road_Scope/1', ...
    'autorouting','on');

add_line(model, ...
    'Road_Input_From_Workspace/1', ...
    'ToW_Road/1', ...
    'autorouting','on');

%% 7. CONFIGURE SIMULATION

set_param(model, ...
    'StartTime','0', ...
    'StopTime','5', ...
    'SolverType','Variable-step', ...
    'Solver','ode45', ...
    'RelTol','1e-5', ...
    'MaxStep','0.001');

%% 8. SAVE MODEL

save_system(model);

fprintf('\n====================================\n');
fprintf('ROAD INPUT CORRECTION COMPLETED!\n');
fprintf('====================================\n');
