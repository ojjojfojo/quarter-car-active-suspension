
%% QUARTER CAR - MAIN PARAMETERS
clearvars;
clc;

%% VEHICLE PARAMETERS
ms = 300;          % Sprung mass (kg)
mu = 40;           % Unsprung mass (kg)

%% SUSPENSION PARAMETERS
ks = 16000;        % Suspension stiffness (N/m)
cs = 1000;         % Suspension damping (Ns/m)

%% TIRE PARAMETERS
kt = 190000;       % Tire stiffness (N/m)

%% ACTUATOR PARAMETERS
Fmax = 3000;       % Maximum actuator force (N)

%% ROAD INPUT
h = 0.05;          % Bump height (m)
Tb = 0.2;          % Bump duration (s)

%% SIMULATION SETTINGS
Tsim = 5;          % Simulation time (s)
RelTol = 1e-5;
MaxStep = 0.001;

%% PID INITIAL GAINS
Kp = 1000;
Ki = 0;
Kd = 100;

%% LQR INITIAL WEIGHTS
Q = diag([100000, 10000, 1000, 100]);
R = 0.001;

disp('Quarter-car parameters loaded.');
