
clc;
clear;
close all;

fprintf('\n===== TWINRIDE-X AI MODEL TRAINING =====\n');

%% LOAD DATASET

rootFolder = fileparts(fileparts(mfilename('fullpath')));

dataFile = fullfile(rootFolder,...
    'AI_Model','Dataset','TwinRideX_AI_Dataset.mat');

load(dataFile,'X');

modelFolder = fullfile(rootFolder,...
    'AI_Model','Models');

if ~exist(modelFolder,'dir')
    mkdir(modelFolder);
end

%% PREPARE FEATURES AND TARGETS

Yclass = X.Road_Class;

Yreg = X.Comfort_RMS;

Xinput = removevars(X,...
    {'Road_Class','Comfort_RMS'});

%% TRAIN-TEST SPLIT

rng(42);

N = height(Xinput);

idx = randperm(N);

nTrain = round(0.8*N);

trainIdx = idx(1:nTrain);
testIdx = idx(nTrain+1:end);

XTrain = Xinput(trainIdx,:);
XTest = Xinput(testIdx,:);

%% REGRESSION MODEL

fprintf('\nTraining comfort regression model...\n');

regressionModel = fitrensemble(...
    XTrain,Yreg(trainIdx),...
    'Method','Bag',...
    'NumLearningCycles',100,...
    'Learners','tree');

predictedComfort = predict(regressionModel,XTest);

actualComfort = Yreg(testIdx);

regressionRMSE = sqrt(mean(...
    (actualComfort-predictedComfort).^2));

SSres = sum((actualComfort-predictedComfort).^2);

SStot = sum((actualComfort-mean(actualComfort)).^2);

regressionR2 = 1-SSres/SStot;

%% CLASSIFICATION MODEL

fprintf('Training road classification model...\n');

classificationModel = fitcensemble(...
    XTrain,Yclass(trainIdx),...
    'Method','Bag',...
    'NumLearningCycles',100,...
    'Learners','tree');

predictedRoad = predict(classificationModel,XTest);

actualRoad = Yclass(testIdx);

classificationAccuracy = ...
    mean(predictedRoad==actualRoad)*100;

%% DISPLAY RESULTS

fprintf('\n===== AI MODEL PERFORMANCE =====\n');

fprintf('Regression RMSE: %.6f m/s^2\n',...
    regressionRMSE);

fprintf('Regression R2: %.4f\n',...
    regressionR2);

fprintf('Classification Accuracy: %.2f %%\n',...
    classificationAccuracy);

%% CONFUSION MATRIX

figure;

confusionchart(actualRoad,predictedRoad);

title('TwinRide-X Road Classification');

%% REGRESSION PLOT

figure;

scatter(actualComfort,predictedComfort,35,'filled');

hold on;

lims = [min(actualComfort),max(actualComfort)];

plot(lims,lims,'r--','LineWidth',1.5);

xlabel('Actual Body Acceleration RMS');

ylabel('Predicted Body Acceleration RMS');

title('TwinRide-X AI Comfort Prediction');

grid on;

legend('Predictions','Ideal Prediction');

%% SAVE MODELS

save(fullfile(modelFolder,...
    'TwinRideX_AI_Models.mat'),...
    'regressionModel',...
    'classificationModel',...
    'regressionRMSE',...
    'regressionR2',...
    'classificationAccuracy');

fprintf('\nAI models saved successfully.\n');

fprintf('===== MODEL TRAINING COMPLETED =====\n');