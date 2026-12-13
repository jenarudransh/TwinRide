
%% TWINRIDE-X: PHASE 2 - VIRTUAL SENSOR MODEL
% Three virtual sensors with measurement noise and bias
% Original Simulink signals remain unchanged.

clc;

%% 1. VERIFY INPUT SIGNALS

requiredSignals = {'t_sensor','body_acc', ...
    'wheel_acc','suspension_travel'};

for i = 1:length(requiredSignals)
    assert(evalin('base', ...
        sprintf('exist(''%s'',''var'')',requiredSignals{i})), ...
        'Missing input variable: %s',requiredSignals{i});
end

% Retrieve signals from base workspace
t = t_sensor(:);
body_acc_ideal = body_acc(:);
wheel_acc_ideal = wheel_acc(:);
suspension_ideal = suspension_travel(:);

N = length(t);

assert(length(body_acc_ideal)==N && ...
       length(wheel_acc_ideal)==N && ...
       length(suspension_ideal)==N, ...
       'Signal dimensions do not match.');

assert(all(isfinite(t)) && all(diff(t)>0), ...
       'Time vector must be finite and strictly increasing.');

%% 2. SENSOR CONFIGURATION

% Body accelerometer
body_noise_std = 0.05;       % m/s^2
body_bias = 0.02;            % m/s^2

% Wheel accelerometer
wheel_noise_std = 0.10;      % m/s^2
wheel_bias = 0.05;           % m/s^2

% Suspension displacement sensor
susp_noise_std = 0.0005;     % m
susp_bias = 0.0002;          % m

%% 3. GENERATE SENSOR NOISE

rng(42);  % Reproducible results

body_noise = body_noise_std * randn(N,1);
wheel_noise = wheel_noise_std * randn(N,1);
susp_noise = susp_noise_std * randn(N,1);

%% 4. GENERATE SENSOR MEASUREMENTS

body_acc_measured = body_acc_ideal ...
    + body_bias + body_noise;

wheel_acc_measured = wheel_acc_ideal ...
    + wheel_bias + wheel_noise;

suspension_measured = suspension_ideal ...
    + susp_bias + susp_noise;

%% 5. CALCULATE SENSOR STATISTICS

fprintf('\n===== TWINRIDE-X SENSOR MODEL =====\n');

fprintf('\nBODY ACCELEROMETER\n');
fprintf('Ideal RMS: %.6f m/s^2\n', ...
    rms(body_acc_ideal));
fprintf('Measured RMS: %.6f m/s^2\n', ...
    rms(body_acc_measured));
fprintf('Noise RMS: %.6f m/s^2\n', ...
    rms(body_noise));

fprintf('\nWHEEL ACCELEROMETER\n');
fprintf('Ideal RMS: %.6f m/s^2\n', ...
    rms(wheel_acc_ideal));
fprintf('Measured RMS: %.6f m/s^2\n', ...
    rms(wheel_acc_measured));
fprintf('Noise RMS: %.6f m/s^2\n', ...
    rms(wheel_noise));

fprintf('\nSUSPENSION DISPLACEMENT SENSOR\n');
fprintf('Ideal RMS: %.6f m\n', ...
    rms(suspension_ideal));
fprintf('Measured RMS: %.6f m\n', ...
    rms(suspension_measured));
fprintf('Noise RMS: %.6f m\n', ...
    rms(susp_noise));

%% 6. PLOT SENSOR OUTPUTS

figure('Name','TwinRide-X Sensor Model', ...
       'Color','w');

tiledlayout(3,1);

nexttile;
plot(t,body_acc_ideal,'b','LineWidth',1.3);
hold on;
plot(t,body_acc_measured,'r--','LineWidth',1);
grid on;
ylabel('Acceleration (m/s^2)');
title('Body Accelerometer');
legend('Ideal','Measured');

nexttile;
plot(t,wheel_acc_ideal,'b','LineWidth',1.3);
hold on;
plot(t,wheel_acc_measured,'r--','LineWidth',1);
grid on;
ylabel('Acceleration (m/s^2)');
title('Wheel Accelerometer');
legend('Ideal','Measured');

nexttile;
plot(t,suspension_ideal,'b','LineWidth',1.3);
hold on;
plot(t,suspension_measured,'r--','LineWidth',1);
grid on;
xlabel('Time (s)');
ylabel('Displacement (m)');
title('Suspension Displacement Sensor');
legend('Ideal','Measured');

sgtitle('TwinRide-X: Ideal vs Noisy Sensor Measurements');

%% 7. SAVE SENSOR DATA

sensorData.time = t;

sensorData.body_acc_ideal = body_acc_ideal;
sensorData.body_acc_measured = body_acc_measured;

sensorData.wheel_acc_ideal = wheel_acc_ideal;
sensorData.wheel_acc_measured = wheel_acc_measured;

sensorData.suspension_ideal = suspension_ideal;
sensorData.suspension_measured = suspension_measured;

sensorData.body_noise = body_noise;
sensorData.wheel_noise = wheel_noise;
sensorData.suspension_noise = susp_noise;

sensorData.configuration.body_noise_std = body_noise_std;
sensorData.configuration.wheel_noise_std = wheel_noise_std;
sensorData.configuration.susp_noise_std = susp_noise_std;

if ~exist('Sensor_Data','dir')
    mkdir('Sensor_Data');
end

save(fullfile('Sensor_Data', ...
    'TwinRideX_SensorData.mat'),'sensorData');

fprintf('\nSensor data saved successfully.\n');
fprintf('File: Sensor_Data/TwinRideX_SensorData.mat\n');

fprintf('\n===== PHASE 2 SENSOR MODEL COMPLETED =====\n');
