
%% TWINRIDE-X : PHASE 1
% Quarter-Car Suspension Digital Twin
% MATLAB R2026a

clc;
close all;

%% STEP 1: LOAD PARAMETERS

run('parameters.m');

%% STEP 2: SELECT ROAD PROFILE

roadType = 'pothole';

fprintf('\nSelected road profile: %s\n', roadType);

%% STEP 3: GENERATE ROAD INPUT

t = params.t;

zr = road_profile(t, roadType, params);

road_ts = timeseries(zr(:),t(:));
%% STEP 4: SOLVE QUARTER-CAR MODEL

odeFunction = @(time,state) ...
    quarter_car_ode(time,state,params,roadType);

options = odeset('RelTol',1e-7,'AbsTol',1e-9);

[tSol,xSol] = ode45(odeFunction, ...
    t,params.x0,options);

%% STEP 5: EXTRACT STATES

zs = xSol(:,1);
zsd = xSol(:,2);

zu = xSol(:,3);
zud = xSol(:,4);

%% STEP 6: CALCULATE ACCELERATIONS

zsdd = zeros(size(tSol));
zudd = zeros(size(tSol));

for k = 1:length(tSol)

    state = xSol(k,:)';

    dx = quarter_car_ode( ...
        tSol(k),state,params,roadType);

    zsdd(k) = dx(2);
    zudd(k) = dx(4);

end

%% STEP 7: CALCULATE SUSPENSION VARIABLES

suspensionTravel = zu - zs;

tireDeflection = zr - zu;

bodyAcceleration = zsdd;

wheelAcceleration = zudd;

%% STEP 8: CALCULATE BASIC METRICS

bodyRMS = sqrt(mean(bodyAcceleration.^2));

wheelRMS = sqrt(mean(wheelAcceleration.^2));

maxSuspensionTravel = max(abs(suspensionTravel));

fprintf('\n===== TWINRIDE-X RESULTS =====\n');

fprintf('Body acceleration RMS: %.4f m/s^2\n',bodyRMS);

fprintf('Wheel acceleration RMS: %.4f m/s^2\n',wheelRMS);

fprintf('Maximum suspension travel: %.4f m\n', ...
    maxSuspensionTravel);

%% STEP 9: PLOT RESULTS

figure('Name','TwinRide-X Quarter Car Simulation', ...
    'Color','w','Position',[100 100 1100 750]);

tiledlayout(3,2,'TileSpacing','compact');

nexttile;

plot(t,zr,'LineWidth',1.5);
grid on;
title('Road Profile');
xlabel('Time (s)');
ylabel('Displacement (m)');

nexttile;

plot(tSol,zs,'LineWidth',1.5);
hold on;
plot(tSol,zu,'LineWidth',1.5);
grid on;
title('Body and Wheel Displacement');
xlabel('Time (s)');
ylabel('Displacement (m)');
legend('Sprung Mass','Unsprung Mass');

nexttile;

plot(tSol,bodyAcceleration,'LineWidth',1.5);
grid on;
title('Body Acceleration');
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');

nexttile;

plot(tSol,wheelAcceleration,'LineWidth',1.5);
grid on;
title('Wheel Acceleration');
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');

nexttile;

plot(tSol,suspensionTravel,'LineWidth',1.5);
grid on;
title('Suspension Travel');
xlabel('Time (s)');
ylabel('Travel (m)');

nexttile;

plot(tSol,tireDeflection,'LineWidth',1.5);
grid on;
title('Dynamic Tire Deflection');
xlabel('Time (s)');
ylabel('Deflection (m)');

sgtitle('TWINRIDE-X: Quarter-Car Digital Twin');

disp('Phase 1 simulation completed successfully.');
