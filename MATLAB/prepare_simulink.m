
function [road_ts, ms, mu, ks, cs, kt, Tsim] = prepare_simulink(roadType)

% Default road profile
if nargin < 1 || isempty(roadType)
    roadType = 'bump';
end

% Standardise road profile name
roadType = lower(strtrim(char(string(roadType))));

% Preserve selected road profile outside this function workspace.
% This protects it if parameters.m contains clearvars.
assignin('base', 'TwinRideX_RoadTypeBackup', roadType);

% Locate and execute parameters.m
matlabDir = fileparts(mfilename('fullpath'));
parametersFile = fullfile(matlabDir, 'parameters.m');

if ~isfile(parametersFile)
    error('parameters.m not found in MATLAB project folder.');
end

run(parametersFile);

% Restore road profile after loading parameters
roadType = evalin('base', 'TwinRideX_RoadTypeBackup');
evalin('base', 'clear TwinRideX_RoadTypeBackup');

% Generate road profile
t = params.t;
zr = road_profile(t, roadType, params);

% Create Simulink road input
road_ts = timeseries(zr, t);

% Vehicle parameters
ms = params.ms;
mu = params.mu;
ks = params.ks;
cs = params.cs;
kt = params.kt;
ct = params.ct;

Tsim = params.t_end;

% Export variables to Simulink base workspace
assignin('base', 'road_ts', road_ts);
assignin('base', 'ms', ms);
assignin('base', 'mu', mu);
assignin('base', 'ks', ks);
assignin('base', 'cs', cs);
assignin('base', 'kt', kt);
assignin('base', 'Tsim', Tsim);
assignin('base', 'selectedRoadProfile', roadType);


assignin('base','ct',ct);

fprintf('\nTwinRide-X workspace initialized.\n');
fprintf('Selected road profile: %s\n', roadType);
fprintf('Road input generated successfully.\n');

end
