
clc;
clear;
close all;

fprintf('\n===== TWINRIDE-X AI PREDICTION =====\n');

%% LOAD TRAINED MODELS

rootFolder = fileparts(fileparts(mfilename('fullpath')));

load(fullfile(rootFolder,...
    'AI_Model','Models','TwinRideX_AI_Models.mat'));

%% LOAD SENSOR DATA

%% LOAD SENSOR DATA

projectRoot = fileparts(fileparts(mfilename('fullpath')));

sensorFile = fullfile(projectRoot, ...
    'Sensor_Model', 'Sensor_Data', ...
    'TwinRideX_SensorData.mat');

S = load(sensorFile);

sensorData = S.sensorData;

cfg = sensorData.configuration;

disp('SENSOR CONFIGURATION:');
disp(cfg);
disp(fieldnames(cfg));

%% EXTRACT SENSOR SIGNALS

body = sensorData.body_acc_measured;

wheel = sensorData.wheel_acc_measured;

susp = sensorData.suspension_measured;

%% EXTRACT VEHICLE PARAMETERS

p = sensorData.configuration;

projectRoot = fileparts(fileparts(mfilename('fullpath')));

sensorFile = fullfile(projectRoot, ...
    'Sensor_Model', 'Sensor_Data', ...
    'TwinRideX_SensorData.mat');

load(sensorFile);

%% VEHICLE PARAMETERS

vehicleParams.ms = 300;
vehicleParams.mu = 40;
vehicleParams.ks = 18000;
vehicleParams.cs = 1500;
vehicleParams.kt = 200000;
vehicleParams.ct = 0;

params = sensorData.configuration;

%% FEATURE EXTRACTION

signals = {body,wheel,susp};

features = [];

for j = 1:3

    s = signals{j};

    features = [features,...
        rms(s),...
        std(s),...
        max(abs(s)),...
        max(s)-min(s),...
        max(abs(s))/(rms(s)+eps)];

end

features = [features,...
    vehicleParams.ms, vehicleParams.mu, vehicleParams.ks,...
    vehicleParams.cs, vehicleParams.kt, vehicleParams.ct];

featureNames = {
    'Body_RMS'
    'Body_STD'
    'Body_Peak'
    'Body_P2P'
    'Body_Crest'
    'Wheel_RMS'
    'Wheel_STD'
    'Wheel_Peak'
    'Wheel_P2P'
    'Wheel_Crest'
    'Susp_RMS'
    'Susp_STD'
    'Susp_Peak'
    'Susp_P2P'
    'Susp_Crest'
    'Sprung_Mass'
    'Unsprung_Mass'
    'Spring_Stiffness'
    'Damping'
    'Tire_Stiffness'
    'Tire_Damping'
    };

inputTable = array2table(features,...
    'VariableNames',featureNames);

%% AI PREDICTION

comfortPrediction = predict(...
    regressionModel,inputTable);

roadPrediction = predict(...
    classificationModel,inputTable);

%% DISPLAY RESULTS

fprintf('\n===== TWINRIDE-X AI RESULTS =====\n');

fprintf('Predicted Road Condition: %s\n',...
    char(roadPrediction));

fprintf('Predicted Body Acceleration RMS: %.5f m/s^2\n',...
    comfortPrediction);

fprintf('\nRegression Model RMSE: %.6f\n',...
    regressionRMSE);

fprintf('Classification Accuracy: %.2f %%\n',...
    classificationAccuracy);

fprintf('\nAI PREDICTION COMPLETED\n');