
%% =========================================================
% QUARTER CAR ACTIVE SUSPENSION
% RUN COMPLETE PROJECT
% PASSIVE vs PID vs LQR
%% =========================================================

clc;

fprintf('\n========================================\n');
fprintf('QUARTER CAR SIMULATION PROJECT\n');
fprintf('========================================\n');

%% 1. PROJECT PATHS

projectRoot = fullfile(getenv('USERPROFILE'), ...
    'Desktop', ...
    'Quarter_Car_Active_Suspension', ...
    'Quarter_Car_Active_Suspension');

setupFolder = fullfile(projectRoot,'01_MATLAB_Setup');

modelFolder = fullfile(projectRoot,'02_Simulink_Models');

resultsFolder = fullfile(projectRoot,'03_Simulation_Results');

figuresFolder = fullfile(projectRoot,'04_Figures');

model = 'Quarter_Car_Active_Suspension';

modelFile = fullfile(modelFolder,[model '.slx']);

if ~isfile(modelFile)
    error('Simulink model not found: %s',modelFile);
end

%% 2. CREATE OUTPUT FOLDERS

if ~exist(resultsFolder,'dir')
    mkdir(resultsFolder);
end

if ~exist(figuresFolder,'dir')
    mkdir(figuresFolder);
end

caseNames = {'Passive','PID','LQR'};

for i = 1:3
    caseFolder = fullfile(resultsFolder,caseNames{i});

    if ~exist(caseFolder,'dir')
        mkdir(caseFolder);
    end
end

%% 3. LOAD PARAMETERS

ms = 300;
mu = 40;

ks = 16000;
cs = 1000;
kt = 190000;

Fmax = 3000;


Tsim = 5;

%% ROAD DISTURBANCE FOR ALL SIMULATIONS

h = 0.05;
Tb = 0.2;

dt = 0.001;
tRoad = (0:dt:Tsim)';

zr = zeros(size(tRoad));

bumpIndex = tRoad <= Tb;

zr(bumpIndex) = h*sin(pi*tRoad(bumpIndex)/Tb);

road_ts = timeseries(zr,tRoad);

assignin('base','road_ts',road_ts);

Kp = 1000;
Ki = 0;
Kd = 100;

Q = diag([100000, 10000, 5000, 100]);
R = 0.001;

%% 4. CALCULATE LQR GAIN

A = [0       0          1       -1;
     0       0          0        1;
    -ks/ms   0        -cs/ms    cs/ms;
     ks/mu  -kt/mu     cs/mu   -cs/mu];

B = [0;0;1/ms;-1/mu];

K = lqr(A,B,Q,R);

fprintf('\nLQR GAIN MATRIX:\n');
disp(K);

%% 5. SEND PARAMETERS TO BASE WORKSPACE

variables = {
    'ms',ms;
    'mu',mu;
    'ks',ks;
    'cs',cs;
    'kt',kt;
    'Fmax',Fmax;
    'h',h;
    'Tb',Tb;
    'Tsim',Tsim;
    'Kp',Kp;
    'Ki',Ki;
    'Kd',Kd;
    'Q',Q;
    'R',R;
    'A',A;
    'B',B;
    'K',K
};

for i = 1:size(variables,1)
    assignin('base',variables{i,1},variables{i,2});
end

%% 6. LOAD THE CORRECT SIMULINK MODEL

if bdIsLoaded(model)

    currentFile = get_param(model,'FileName');

    if ~strcmpi(currentFile,modelFile)
        error('A different model with this name is loaded.');
    end

else

    load_system(modelFile);

end

open_system(model);

%% 7. CHECK IMPORTANT SUBSYSTEM PORTS

% Clock should have one output.
clockPorts = get_param([model '/Clock'],'PortHandles');

if numel(clockPorts.Outport) ~= 1
    error('Clock subsystem must have one output.');
end

% Road profile must have one input and one output.
roadPorts = get_param([model '/Road_Profile'],'PortHandles');

if numel(roadPorts.Inport) ~= 1 || ...
        numel(roadPorts.Outport) ~= 1

    error('Road_Profile must have one input and one output.');

end

% PID subsystem must have one input and one output.
pidPorts = get_param([model '/PID_Controller'],'PortHandles');

if numel(pidPorts.Inport) ~= 1 || ...
        numel(pidPorts.Outport) ~= 1

    error('PID_Controller must have one input and one output.');

end

fprintf('\nSubsystem port checks passed.\n');

%% 8. CONFIGURE TO WORKSPACE BLOCKS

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
        'SaveFormat','Timeseries', ...
        'Decimation','1');

end

%% 9. CONFIGURE SIMULATION SETTINGS

set_param(model, ...
    'StartTime','0', ...
    'StopTime',num2str(Tsim), ...
    'SolverType','Variable-step', ...
    'Solver','ode45', ...
    'RelTol','1e-5', ...
    'MaxStep','0.001', ...
    'ReturnWorkspaceOutputs','on');

%% 10. INITIALIZE RESULTS

results = struct();

RMS_Acceleration = zeros(3,1);
RMS_Suspension = zeros(3,1);
RMS_Tire_Force = zeros(3,1);
RMS_Actuator_Force = zeros(3,1);

%% 11. RUN ALL THREE CONTROLLERS

for i = 1:3

    controllerName = caseNames{i};

    fprintf('\n====================================\n');
    fprintf('RUNNING: %s SUSPENSION\n',upper(controllerName));
    fprintf('====================================\n');

    % Select controller
    set_param([model '/Controller_Index'], ...
        'Value',num2str(i));

    % Update model
    set_param(model,'SimulationCommand','update');

    % Run simulation
    simOut = sim(model, ...
        'ReturnWorkspaceOutputs','on');

    fprintf('%s simulation completed.\n',controllerName);

    %% EXTRACT SIMULATION DATA

    results.(controllerName).acceleration = ...
        readSignal(simOut,'acc_body');

    results.(controllerName).bodyDisplacement = ...
        readSignal(simOut,'body_disp');

    results.(controllerName).suspensionDeflection = ...
        readSignal(simOut,'susp_def');

    results.(controllerName).tireForce = ...
        readSignal(simOut,'tire_force');

    results.(controllerName).actuatorForce = ...
        readSignal(simOut,'act_force');

    %% CALCULATE RMS

    RMS_Acceleration(i) = sqrt(mean( ...
        results.(controllerName).acceleration.data.^2));

    RMS_Suspension(i) = sqrt(mean( ...
        results.(controllerName).suspensionDeflection.data.^2));

    RMS_Tire_Force(i) = sqrt(mean( ...
        results.(controllerName).tireForce.data.^2));

    RMS_Actuator_Force(i) = sqrt(mean( ...
        results.(controllerName).actuatorForce.data.^2));

    %% SAVE INDIVIDUAL RESULTS

    caseData = results.(controllerName);

    save(fullfile(resultsFolder,controllerName, ...
        [controllerName '_Results.mat']),'caseData');

    fprintf('%s results saved.\n',controllerName);

end

%% 12. CREATE PERFORMANCE COMPARISON TABLE

Controller = caseNames';

comparison = table(Controller, ...
    RMS_Acceleration, ...
    RMS_Suspension, ...
    RMS_Tire_Force, ...
    RMS_Actuator_Force);

disp('====================================');
disp('PERFORMANCE COMPARISON');
disp('====================================');

disp(comparison);

writetable(comparison, ...
    fullfile(resultsFolder,'Performance_Comparison.xlsx'));

%% 13. SAVE ALL SIMULATION RESULTS

save(fullfile(resultsFolder,'All_Results.mat'), ...
    'results','comparison','K','Q','R','A','B');

%% 14. GRAPH 1 - BODY ACCELERATION

figure('Name','Body Acceleration Comparison');

plot(results.Passive.acceleration.time, ...
    results.Passive.acceleration.data, ...
    'Color',[0.45 0.45 0.45],'LineWidth',1.5);

hold on;

plot(results.PID.acceleration.time, ...
    results.PID.acceleration.data, ...
    'b','LineWidth',1.5);

plot(results.LQR.acceleration.time, ...
    results.LQR.acceleration.data, ...
    'Color',[0.9 0.4 0.1],'LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
title('Sprung Mass Acceleration');
legend('Passive','PID','LQR','Location','best');

saveas(gcf,fullfile(figuresFolder, ...
    'Body_Acceleration.png'));

%% 15. GRAPH 2 - BODY DISPLACEMENT

figure('Name','Body Displacement Comparison');

plot(results.Passive.bodyDisplacement.time, ...
    results.Passive.bodyDisplacement.data, ...
    'Color',[0.45 0.45 0.45],'LineWidth',1.5);

hold on;

plot(results.PID.bodyDisplacement.time, ...
    results.PID.bodyDisplacement.data, ...
    'b','LineWidth',1.5);

plot(results.LQR.bodyDisplacement.time, ...
    results.LQR.bodyDisplacement.data, ...
    'Color',[0.9 0.4 0.1],'LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Displacement (m)');
title('Sprung Mass Displacement');
legend('Passive','PID','LQR','Location','best');

saveas(gcf,fullfile(figuresFolder, ...
    'Body_Displacement.png'));

%% 16. GRAPH 3 - SUSPENSION DEFLECTION

figure('Name','Suspension Deflection Comparison');

plot(results.Passive.suspensionDeflection.time, ...
    results.Passive.suspensionDeflection.data, ...
    'Color',[0.45 0.45 0.45],'LineWidth',1.5);

hold on;

plot(results.PID.suspensionDeflection.time, ...
    results.PID.suspensionDeflection.data, ...
    'b','LineWidth',1.5);

plot(results.LQR.suspensionDeflection.time, ...
    results.LQR.suspensionDeflection.data, ...
    'Color',[0.9 0.4 0.1],'LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Deflection (m)');
title('Suspension Deflection');
legend('Passive','PID','LQR','Location','best');

saveas(gcf,fullfile(figuresFolder, ...
    'Suspension_Deflection.png'));

%% 17. GRAPH 4 - DYNAMIC TIRE FORCE

figure('Name','Dynamic Tire Force Comparison');

plot(results.Passive.tireForce.time, ...
    results.Passive.tireForce.data, ...
    'Color',[0.45 0.45 0.45],'LineWidth',1.5);

hold on;

plot(results.PID.tireForce.time, ...
    results.PID.tireForce.data, ...
    'b','LineWidth',1.5);

plot(results.LQR.tireForce.time, ...
    results.LQR.tireForce.data, ...
    'Color',[0.9 0.4 0.1],'LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Dynamic Tire Force (N)');
title('Dynamic Tire Force');
legend('Passive','PID','LQR','Location','best');

saveas(gcf,fullfile(figuresFolder, ...
    'Dynamic_Tire_Force.png'));

%% 18. GRAPH 5 - ACTUATOR FORCE

figure('Name','Actuator Force Comparison');

plot(results.Passive.actuatorForce.time, ...
    results.Passive.actuatorForce.data, ...
    'Color',[0.45 0.45 0.45],'LineWidth',1.5);

hold on;

plot(results.PID.actuatorForce.time, ...
    results.PID.actuatorForce.data, ...
    'b','LineWidth',1.5);

plot(results.LQR.actuatorForce.time, ...
    results.LQR.actuatorForce.data, ...
    'Color',[0.9 0.4 0.1],'LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Actuator Force (N)');
title('Actuator Force Comparison');
legend('Passive','PID','LQR','Location','best');

saveas(gcf,fullfile(figuresFolder, ...
    'Actuator_Force.png'));

%% 19. FINAL MESSAGE

fprintf('\n========================================\n');
fprintf('ALL SIMULATIONS COMPLETED SUCCESSFULLY!\n');
fprintf('========================================\n');

fprintf('\nRESULTS FOLDER:\n%s\n',resultsFolder);

fprintf('\nFIGURES FOLDER:\n%s\n',figuresFolder);

disp('Performance comparison saved.');
disp('All individual simulation files saved.');
disp('All five comparison figures generated.');

%% =========================================================
% LOCAL FUNCTION - READ TIMESERIES
%% =========================================================

function S = readSignal(simOut,variableName)

    try
        loggedData = simOut.get(variableName);
    catch
        error('Could not retrieve signal: %s',variableName);
    end

    if isempty(loggedData)
        error('Signal %s is empty.',variableName);
    end

    if isa(loggedData,'timeseries')

        S.time = loggedData.Time(:);
        S.data = squeeze(loggedData.Data);

    elseif isstruct(loggedData) && ...
            isfield(loggedData,'time') && ...
            isfield(loggedData,'signals')

        S.time = loggedData.time(:);
        S.data = squeeze(loggedData.signals.values);

    else

        error(['Unexpected data format for %s. ' ...
               'Expected Timeseries format.'],variableName);

    end

    S.data = double(S.data(:));

    if length(S.time) ~= length(S.data)
        error('Time and data lengths do not match for %s.', ...
            variableName);
    end

end
