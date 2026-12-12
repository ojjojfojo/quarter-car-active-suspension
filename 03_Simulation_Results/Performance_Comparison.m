
%% LOAD SIMULATION RESULTS

load('Passive_Results.mat');
load('PID_Results.mat');
load('LQR_Results.mat');

%% CALCULATE RMS VALUES

rms_value = @(x) sqrt(mean(x.^2));

% Sprung mass acceleration
RMS_Acc = [
    rms_value(passive.acc.Data)
    rms_value(pid_results.acc.Data)
    rms_value(lqr_results.acc.Data)
];

% Suspension deflection
RMS_Susp = [
    rms_value(passive.susp.Data)
    rms_value(pid_results.susp.Data)
    rms_value(lqr_results.susp.Data)
];

% Dynamic tire force
RMS_Tire = [
    rms_value(passive.tire.Data)
    rms_value(pid_results.tire.Data)
    rms_value(lqr_results.tire.Data)
];

% Actuator force
RMS_Force = [
    rms_value(passive.force.Data)
    rms_value(pid_results.force.Data)
    rms_value(lqr_results.force.Data)
];

%% DISPLAY TABLE

Controller = ["Passive"; "PID"; "LQR"];

Results = table(Controller, RMS_Acc, ...
    RMS_Susp, RMS_Tire, RMS_Force);

disp(Results);

writetable(Results,'Performance_Comparison.xlsx');
