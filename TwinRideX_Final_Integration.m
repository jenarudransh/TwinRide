
%% TWINRIDE-X FINAL INTEGRATION
% Simulink + Sensor Features + AI Classification + AI Regression

clc;

% Get road profile selected in the app
if evalin('base', "exist('selectedRoadProfile','var')")
    roadType = evalin('base', 'selectedRoadProfile');
else
    roadType = 'bump';
end

fprintf('Selected road profile: %s\n', roadType);

fprintf('\n========================================\n');
fprintf('       TWINRIDE-X FINAL INTEGRATION\n');
fprintf('========================================\n');

%% 1. LOCATE PROJECT ROOT

candidates = {pwd, fileparts(pwd)};
rootDir = '';

for k = 1:numel(candidates)
    if isfolder(fullfile(candidates{k},'AI_Model')) && ...
       isfolder(fullfile(candidates{k},'Simulink'))
        rootDir = candidates{k};
        break;
    end
end

if isempty(rootDir)
    error('TwinRideX project root not found. Open the project root folder.');
end

fprintf('\nProject root: %s\n',rootDir);

simFolder = fullfile(rootDir,'Simulink');
matlabFolder = fullfile(rootDir,'MATLAB');
aiFolder = fullfile(rootDir,'AI_Model');
modelFolder = fullfile(aiFolder,'Models');
resultFolder = fullfile(rootDir,'Results');

if ~isfolder(resultFolder)
    mkdir(resultFolder);
end


%% 2. PREPARE SIMULINK INPUT

fprintf('\n[1/6] Preparing vehicle simulation...\n');

prepareFile = fullfile(matlabFolder,'prepare_simulink.m');
modelFile = fullfile(simFolder,'TwinRideX_QuarterCar.slx');

if ~isfile(prepareFile) || ~isfile(modelFile)
    error('Required Simulink files are missing.');
end

addpath(matlabFolder);
addpath(simFolder);

% Read road profile selected in App Designer
if evalin('base', "exist('selectedRoadProfile','var')")
    roadType = evalin('base', 'selectedRoadProfile');
else
    roadType = 'bump';
end

% Prepare selected road input
[road_ts, ms, mu, ks, cs, kt, Tsim] = ...
    prepare_simulink(roadType);

fprintf('Road input and vehicle parameters initialized.\n');


%% 3. EXECUTE SIMULINK

fprintf('\n[2/6] Running quarter-car simulation...\n');

load_system(modelFile);

simOut = sim('TwinRideX_QuarterCar', 'StopTime', num2str(Tsim));

fprintf('Simulink execution successful.\n');

%% 4. EXTRACT SIMULATION SIGNALS

fprintf('\n[3/6] Extracting vehicle signals...\n');

simData = simOut.get('simulink_outputs');

signalData = extractTwinRideData(simData);

% Use logged signals if the To Workspace output
% does not contain all three channels.

if size(signalData,2) < 3

    try
        logs = simOut.get('logsout');

        if isa(logs,'Simulink.SimulationData.Dataset')

            tempSignals = [];

            for k = 1:logs.numElements
                element = logs.getElement(k);
                values = element.Values;

                if isa(values,'timeseries')
                    v = squeeze(values.Data);
                    if isvector(v)
                        v = v(:);
                    end

                    if isempty(tempSignals)
                        tempSignals = v;
                    elseif size(v,1) == size(tempSignals,1)
                        tempSignals = [tempSignals,v];
                    end
                end
            end

            if size(tempSignals,2) >= 3
                signalData = tempSignals;
            end
        end
    catch
        warning('Could not retrieve additional logged signals.');
    end
end

if size(signalData,2) < 3
    error(['At least three signal channels are required: ', ...
        'body acceleration, wheel acceleration and suspension response. ', ...
        'Inspect simulink_outputs/logsout and connect the three signals.']);
end

bodyAcc = signalData(:,1);
wheelAcc = signalData(:,2);
suspAcc = signalData(:,3);

valid = all(isfinite([bodyAcc,wheelAcc,suspAcc]),2);

bodyAcc = bodyAcc(valid);
wheelAcc = wheelAcc(valid);
suspAcc = suspAcc(valid);

if numel(bodyAcc) < 10
    error('Insufficient valid simulation samples.');
end

fprintf('Extracted %d valid samples.\n',numel(bodyAcc));

%% 5. LOAD TRAINED AI MODELS

fprintf('\n[4/6] Loading trained AI models...\n');

modelFileAI = fullfile(modelFolder,'TwinRideX_AI_Models.mat');

if ~isfile(modelFileAI)
    error('Trained AI model file not found: %s',modelFileAI);
end

M = load(modelFileAI);

classificationModel = M.classificationModel;
regressionModel = M.regressionModel;

fprintf('Classification model loaded.\n');
fprintf('Regression model loaded.\n');

%% 6. BUILD 21 AI FEATURES

fprintf('\n[5/6] Extracting AI features...\n');

signalStats = @(s) [ ...
    rms(s), ...
    std(s), ...
    max(abs(s)), ...
    max(s)-min(s), ...
    max(abs(s))/(rms(s)+eps)];

bodyFeatures = signalStats(bodyAcc);
wheelFeatures = signalStats(wheelAcc);
suspFeatures = signalStats(suspAcc);

% Read vehicle parameters prepared for Simulink.
% Defaults match the nominal dataset configuration.

ms = getTwinRideParameter('ms',300);
mu = getTwinRideParameter('mu',40);
ks = getTwinRideParameter('ks',18000);
cs = getTwinRideParameter('cs',1500);
kt = getTwinRideParameter('kt',200000);
ct = getTwinRideParameter('ct',0);

% Use the 21 feature order from dataset generation.

featureNames = { ...
    'Body_RMS','Body_STD','Body_Peak','Body_P2P','Body_Crest', ...
    'Wheel_RMS','Wheel_STD','Wheel_Peak','Wheel_P2P','Wheel_Crest', ...
    'Susp_RMS','Susp_STD','Susp_Peak','Susp_P2P','Susp_Crest', ...
    'Sprung_Mass','Unsprung_Mass','Spring_Stiffness', ...
    'Damping','Tire_Stiffness','Tire_Damping'};

featureVector = [ ...
    bodyFeatures, ...
    wheelFeatures, ...
    suspFeatures, ...
    ms,mu,ks,cs,kt,ct];

if numel(featureVector) ~= 21
    error('AI feature count mismatch.');
end

Xnew = array2table(featureVector, ...
    'VariableNames',featureNames);

%% 7. EXECUTE BOTH AI PREDICTIONS

fprintf('\nRunning AI road classification...\n');

predictedRoad = predict(classificationModel,Xnew);

fprintf('Running AI comfort regression...\n');

predictedComfort = predict(regressionModel,Xnew);

%% 8. DISPLAY RESULTS

fprintf('\n========================================\n');
fprintf('          TWINRIDE-X AI RESULTS\n');
fprintf('========================================\n');

fprintf('Predicted Road Condition: %s\n', ...
    char(string(predictedRoad)));

fprintf('Predicted Body Acceleration RMS: %.5f m/s^2\n', ...
    predictedComfort);

fprintf('\nRegression RMSE: %.6f\n',M.regressionRMSE);
fprintf('Regression R2: %.4f\n',M.regressionR2);
fprintf('Classification Accuracy: %.2f %%\n', ...
    M.classificationAccuracy);

%% 9. GENERATE FINAL VISUALIZATION

%% SAVE DASHBOARD WITHOUT DISPLAYING FIGURE

fig = figure('Visible','off', ...
    'Name','TwinRide-X Dashboard', ...
    'NumberTitle','off');

% KEEP YOUR EXISTING FOUR-PANEL SUBPLOT AND PLOTTING CODE HERE

dashboardPath = fullfile(rootDir, 'Results', ...
    'TwinRideX_Final_Dashboard.png');

saveas(fig, dashboardPath);

close(fig);

fprintf('Dashboard saved without opening a separate window.\n');

t = (0:numel(bodyAcc)-1)';

subplot(2,2,1);
plot(t,bodyAcc,'LineWidth',1);
title('Body Acceleration');
xlabel('Sample');
ylabel('Acceleration (m/s^2)');
grid on;

subplot(2,2,2);
plot(t,wheelAcc,'LineWidth',1);
title('Wheel Acceleration');
xlabel('Sample');
ylabel('Acceleration (m/s^2)');
grid on;

subplot(2,2,3);
plot(t,suspAcc,'LineWidth',1);
title('Suspension Response');
xlabel('Sample');
ylabel('Response');
grid on;

subplot(2,2,4);
bar([bodyFeatures(1),wheelFeatures(1),suspFeatures(1)]);
set(gca,'XTickLabel',{'Body','Wheel','Suspension'});
ylabel('RMS');
title('Vehicle Response Comparison');
grid on;

sgtitle('TWINRIDE-X AI VEHICLE MONITORING');

saveas(gcf,fullfile(resultFolder, ...
    'TwinRideX_Final_Dashboard.png'));

%% 10. SAVE FINAL INTEGRATION RESULTS

TwinRideX_FinalResults = struct();

TwinRideX_FinalResults.roadCondition = predictedRoad;
TwinRideX_FinalResults.predictedComfort = predictedComfort;
TwinRideX_FinalResults.bodyAcceleration = bodyAcc;
TwinRideX_FinalResults.wheelAcceleration = wheelAcc;
TwinRideX_FinalResults.suspensionResponse = suspAcc;
TwinRideX_FinalResults.features = Xnew;
TwinRideX_FinalResults.regressionRMSE = M.regressionRMSE;
TwinRideX_FinalResults.regressionR2 = M.regressionR2;
TwinRideX_FinalResults.classificationAccuracy = ...
    M.classificationAccuracy;

save(fullfile(resultFolder,'TwinRideX_FinalResults.mat'), ...
    'TwinRideX_FinalResults');

fprintf('\n========================================\n');
fprintf('      INTEGRATION COMPLETED\n');
fprintf('========================================\n');

fprintf('Dashboard saved in Results folder.\n');
fprintf('Final results saved successfully.\n');


%% LOCAL HELPER FUNCTIONS

function data = extractTwinRideData(x)

    if isa(x,'timeseries')
        data = squeeze(x.Data);

    elseif isnumeric(x)
        data = x;

    elseif isstruct(x)

        if isfield(x,'signals') && isfield(x.signals,'values')
            data = x.signals.values;

        elseif isfield(x,'Data')
            data = x.Data;

        else
            error('Unsupported Simulink structure format.');
        end

    else
        error('Unsupported simulation output class: %s',class(x));
    end

    if isvector(data)
        data = data(:);
    end

    if ndims(data) > 2
        error('Simulation output has unsupported dimensions.');
    end

    data = double(data);
end


function value = getTwinRideParameter(name,defaultValue)

    if evalin('base',sprintf('exist(''%s'',''var'')',name))
        value = evalin('base',name);
    else
        value = defaultValue;
        warning('Parameter %s not found. Using nominal value.',name);
    end

end
