
%% TWINRIDE-X : QUARTER CAR PARAMETERS
% MATLAB R2026a

clearvars -except params

% Sprung mass (kg)
params.ms = 300;

% Unsprung mass (kg)
params.mu = 40;

% Suspension spring stiffness (N/m)
params.ks = 18000;

% Suspension damping coefficient (Ns/m)
params.cs = 1500;

% Tire stiffness (N/m)
params.kt = 200000;

% Tire damping (Ns/m), initially neglected
params.ct = 0;

% Simulation settings
params.t_start = 0;
params.t_end = 10;
params.dt = 0.001;

% Time vector
params.t = (params.t_start:params.dt:params.t_end)';

% Initial conditions
% [Body displacement; Body velocity;
%  Wheel displacement; Wheel velocity]

params.x0 = [0; 0; 0; 0];

disp('TwinRide-X parameters loaded successfully.');
disp(params);
