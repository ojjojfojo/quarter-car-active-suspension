
%% LQR DESIGN FOR QUARTER CAR

% Load vehicle parameters
run('Parameters.m');

% State vector:
% x = [zs-zu; zu-zr; vs; vu]

A = [0       0          1       -1;
     0       0          0        1;
    -ks/ms   0        -cs/ms    cs/ms;
     ks/mu  -kt/mu     cs/mu   -cs/mu];

B = [0; 0; 1/ms; -1/mu];

% LQR weighting matrices
Q = diag([100000, 10000, 1000, 100]);
R = 0.001;

% Calculate optimal gain
K = lqr(A,B,Q,R);

disp('LQR Gain Matrix:');
disp(K);

% Save gain
save('LQR_Gains.mat','K','Q','R','A','B');
