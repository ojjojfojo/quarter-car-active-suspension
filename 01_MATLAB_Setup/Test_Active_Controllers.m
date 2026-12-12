
%% TEST PID AND LQR CONTROLLERS

clc;

model = 'Quarter_Car_Active_Suspension';

%% VEHICLE PARAMETERS

ms = 300;
mu = 40;

ks = 16000;
cs = 1000;
kt = 190000;

Fmax = 3000;

h = 0.05;
Tb = 0.2;
Tsim = 5;

% PID initial gains
Kp = 1000;
Ki = 0;
Kd = 100;

% LQR weights
Q = diag([100000,10000,1000,100]);
R = 0.001;

%% CREATE ROAD INPUT

dt = 0.001;
tRoad = (0:dt:Tsim)';

zr = zeros(size(tRoad));

bumpIndex = tRoad <= Tb;

zr(bumpIndex) = h*sin(pi*tRoad(bumpIndex)/Tb);

road_ts = timeseries(zr,tRoad);

%% CALCULATE LQR

A = [0       0          1       -1;
     0       0          0        1;
    -ks/ms   0        -cs/ms    cs/ms;
     ks/mu  -kt/mu     cs/mu   -cs/mu];

B = [0;0;1/ms;-1/mu];

K = lqr(A,B,Q,R);

%% SEND VARIABLES TO BASE WORKSPACE

names = {'ms','mu','ks','cs','kt','Fmax', ...
         'h','Tb','Tsim','Kp','Ki','Kd', ...
         'Q','R','A','B','K','road_ts'};

values = {ms,mu,ks,cs,kt,Fmax, ...
          h,Tb,Tsim,Kp,Ki,Kd, ...
          Q,R,A,B,K,road_ts};

for i = 1:length(names)
    assignin('base',names{i},values{i});
end

%% LOAD MODEL

if ~bdIsLoaded(model)
    error('Open your Simulink model first.');
end

%% TEST PID AND LQR

controllers = {
    'PID', 2
    'LQR', 3
};

for i = 1:2

    name = controllers{i,1};
    index = controllers{i,2};

    fprintf('\n================================\n');
    fprintf('TESTING %s CONTROLLER\n',name);
    fprintf('================================\n');

    set_param([model '/Controller_Index'], ...
        'Value',num2str(index));

    simOut = sim(model, ...
        'ReturnWorkspaceOutputs','on');

    % Read results
    acc = simOut.get('acc_body');
    body = simOut.get('body_disp');
    susp = simOut.get('susp_def');
    tire = simOut.get('tire_force');
    force = simOut.get('act_force');

    if isempty(acc) || isempty(force)
        error('%s simulation outputs are missing.',name);
    end

    % Calculate RMS and peak values
    fprintf('Body acceleration RMS: %.6f m/s^2\n', ...
        sqrt(mean(double(acc.Data(:)).^2)));

    fprintf('Body acceleration peak: %.6f m/s^2\n', ...
        max(abs(double(acc.Data(:)))));

    fprintf('Body displacement peak: %.6f m\n', ...
        max(abs(double(body.Data(:)))));

    fprintf('Suspension deflection peak: %.6f m\n', ...
        max(abs(double(susp.Data(:)))));

    fprintf('Dynamic tire force peak: %.6f N\n', ...
        max(abs(double(tire.Data(:)))));

    fprintf('Actuator force peak: %.6f N\n', ...
        max(abs(double(force.Data(:)))));

    % Save individual results
    save([name '_Active_Test.mat'], ...
        'acc','body','susp','tire','force','K');

end

fprintf('\nPID AND LQR TESTS COMPLETED.\n');
