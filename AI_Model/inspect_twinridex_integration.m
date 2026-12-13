
clc;
clear;

fprintf('\n===== TWINRIDE-X INTEGRATION SETUP =====\n');

rootFolder = fileparts(fileparts(mfilename('fullpath')));

%% 1. LOAD TRAINED MODELS

modelPath = fullfile(rootFolder,...
    'AI_Model','Models','TwinRideX_AI_Models.mat');

M = load(modelPath);

classificationModel = M.classificationModel;
regressionModel = M.regressionModel;

fprintf('\nAI MODELS LOADED SUCCESSFULLY\n');

fprintf('Classification model: %s\n',class(classificationModel));
fprintf('Regression model: %s\n',class(regressionModel));

%% 2. INSPECT TRAINING FEATURES

datasetPath = fullfile(rootFolder,...
    'AI_Model','Dataset','TwinRideX_AI_Dataset.mat');

D = load(datasetPath);

fprintf('\n===== DATASET VARIABLES =====\n');
disp(fieldnames(D));

if isfield(D,'featureNames')
    fprintf('\n===== TRAINING FEATURE NAMES =====\n');
    disp(D.featureNames);
end

fprintf('\n===== CLASSIFICATION PREDICTORS =====\n');
try
    disp(classificationModel.PredictorNames);
catch
    disp('Predictor names not exposed through this property.');
end

fprintf('\n===== REGRESSION PREDICTORS =====\n');
try
    disp(regressionModel.PredictorNames);
catch
    disp('Predictor names not exposed through this property.');
end

%% 3. LOAD SIMULINK MODEL

mdl = 'TwinRideX_QuarterCar';

slxPath = fullfile(rootFolder,...
    'Simulink',[mdl '.slx']);

load_system(slxPath);

fprintf('\n===== SIMULINK BLOCKS =====\n');

blocks = find_system(mdl,...
    'LookUnderMasks','all',...
    'FollowLinks','on',...
    'Type','Block');

for k = 1:numel(blocks)

    blockType = get_param(blocks{k},'BlockType');

    if ismember(blockType,...
            {'ToWorkspace','Outport','Inport','Scope'})

        fprintf('\nBlock: %s\n',blocks{k});
        fprintf('Type: %s\n',blockType);

        if strcmp(blockType,'ToWorkspace')
            fprintf('Variable: %s\n',...
                get_param(blocks{k},'VariableName'));
        end
    end
end

%% 4. CHECK SIGNAL LOGGING

fprintf('\n===== SIGNAL LOGGING =====\n');

try
    disp(get_param(mdl,'SignalLogging'));
    disp(get_param(mdl,'SignalLoggingName'));
catch
    disp('Signal logging information unavailable.');
end

fprintf('\n===== INTEGRATION INSPECTION COMPLETED =====\n');
