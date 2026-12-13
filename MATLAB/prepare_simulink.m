
function [road_ts, ms, mu, ks, cs, kt, Tsim] = prepare_simulink()

% Load vehicle parameters
run('parameters.m');

% Select road condition
roadType = 'bump';

% Generate road profile
t = params.t;
zr = road_profile(t, roadType, params);

% Create road input timeseries
road_ts = timeseries(zr, t);

% Export parameters to base workspace for Simulink
ms = params.ms;
mu = params.mu;
ks = params.ks;
cs = params.cs;
kt = params.kt;

Tsim = params.t_end;

assignin('base', 'road_ts', road_ts);
assignin('base', 'ms', ms);
assignin('base', 'mu', mu);
assignin('base', 'ks', ks);
assignin('base', 'cs', cs);
assignin('base', 'kt', kt);
assignin('base', 'Tsim', Tsim);

fprintf('TwinRide-X Simulink workspace initialized.\n');
fprintf('Road profile: %s\n', roadType);

end
