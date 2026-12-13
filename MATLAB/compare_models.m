
%% TWINRIDE-X: MATLAB ODE45 vs SIMULINK VALIDATION
clc;

% Get latest Simulink output
ts = simOut.get('simulink_outputs');

t_sim = ts.Time(:);
Y = squeeze(ts.Data);

% Ensure six output channels
assert(size(Y,2)==6, ...
    'Expected six Simulink output channels.');

% CONFIRMED CHANNEL MAPPING
road_sim       = Y(:,1);
zs_sim         = Y(:,2);
zu_sim         = Y(:,3);
body_acc_sim   = Y(:,4);
wheel_acc_sim  = Y(:,5);
travel_sim     = Y(:,6);

% Convert reference signals to column vectors
t_ref = tSol(:);

% Interpolate MATLAB reference signals
zs_ref = interp1(t_ref,zs(:),t_sim,'linear');
zu_ref = interp1(t_ref,zu(:),t_sim,'linear');

body_acc_ref = interp1(t_ref,bodyAcceleration(:), ...
    t_sim,'linear');

wheel_acc_ref = interp1(t_ref,wheelAcceleration(:), ...
    t_sim,'linear');

travel_ref = interp1(t_ref,suspensionTravel(:), ...
    t_sim,'linear');

% Calculate RMSE
errors = [
    sqrt(mean((zs_ref-zs_sim).^2))
    sqrt(mean((zu_ref-zu_sim).^2))
    sqrt(mean((body_acc_ref-body_acc_sim).^2))
    sqrt(mean((wheel_acc_ref-wheel_acc_sim).^2))
    sqrt(mean((travel_ref-travel_sim).^2))
    ];

names = {
    'Body Displacement'
    'Wheel Displacement'
    'Body Acceleration'
    'Wheel Acceleration'
    'Suspension Travel'
    };

% Display channel verification
fprintf('\nSIMULINK CHANNEL VERIFICATION\n');

for i=1:6
    fprintf('Channel %d maximum = %.6f\n', ...
        i,max(abs(Y(:,i))));
end

% Display validation report
fprintf('\n====================================\n');
fprintf(' TWINRIDE-X MODEL VALIDATION REPORT\n');
fprintf('====================================\n');

for i=1:5
    fprintf('%-25s RMSE = %.8e\n', ...
        names{i},errors(i));
end

% Plot body acceleration comparison
figure('Name','TwinRide-X Validation');

plot(t_sim,body_acc_ref,'b','LineWidth',1.5);
hold on;

plot(t_sim,body_acc_sim,'r--','LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
title('ODE45 vs Simulink: Body Acceleration');

legend('MATLAB ODE45','Simulink');
xlim([0 10]);
