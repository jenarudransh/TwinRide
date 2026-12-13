
clc;
clear;
close all;

fprintf('\n===== TWINRIDE-X AI DATASET GENERATION =====\n');

%% FOLDERS

rootFolder = fileparts(fileparts(mfilename('fullpath')));

dataFolder = fullfile(rootFolder,'AI_Model','Dataset');

if ~exist(dataFolder,'dir')
    mkdir(dataFolder);
end

%% SIMULATION SETTINGS

N = 400;

dt = 0.01;
T = 10;

t = (0:dt:T)';
n = length(t);

rng(42);

%% DATA STORAGE

featureData = [];
roadLabels = [];
targetComfort = [];

%% ROAD CATEGORIES

roadTypes = ["Smooth","Moderate","Rough","Pothole"];

%% GENERATE SCENARIOS

for k = 1:N

    roadClass = randi(4);

    %% VEHICLE PARAMETERS

    ms = 300 + randn()*15;
    mu = 40 + randn()*2;

    ks = 18000 + randn()*1200;
    cs = 1500 + randn()*150;

    kt = 200000;
    ct = 0;

    %% ROAD PROFILE GENERATION

    switch roadClass

        case 1
            road = 0.001*randn(n,1);

        case 2
            road = 0.003*randn(n,1);

        case 3
            road = 0.006*randn(n,1);

        case 4

            road = 0.001*randn(n,1);

            bumpTime = 2 + 5*rand();

            bumpWidth = 0.08 + 0.08*rand();

            road = road + ...
                0.035*exp(-((t-bumpTime)/bumpWidth).^2);

    end

    %% SMOOTH ROAD SIGNAL

    road = smoothdata(road,'gaussian',7);

    roadVelocity = gradient(road,dt);

    %% QUARTER CAR STATE SPACE MODEL

    A = [0 0 1 0;
         0 0 0 1;
        -ks/ms ks/ms -cs/ms cs/ms;
         ks/mu -(ks+kt)/mu cs/mu -(cs+ct)/mu];

    B = [0 0;
         0 0;
         0 0;
         kt/mu ct/mu];

    C = [-ks/ms ks/ms -cs/ms cs/ms;
          ks/mu -(ks+kt)/mu cs/mu -(cs+ct)/mu;
          1 -1 0 0];

    D = [0 0;
        -kt/mu -ct/mu;
         0 0];

    sys = ss(A,B,C,D);

    %% SIMULATION

    U = [road roadVelocity];

    Y = lsim(sys,U,t);

    bodyAcc = Y(:,1);
    wheelAcc = Y(:,2);
    suspension = Y(:,3);

    %% SENSOR NOISE

    bodyMeasured = bodyAcc + 0.05*randn(n,1);

    wheelMeasured = wheelAcc + 0.10*randn(n,1);

    suspensionMeasured = suspension + ...
        0.0005*randn(n,1);

    %% FEATURE EXTRACTION

    signals = {bodyMeasured,...
               wheelMeasured,...
               suspensionMeasured};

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

    %% VEHICLE CONFIGURATION FEATURES

    features = [features,...
                ms,mu,ks,cs,kt,ct];

    %% TARGET VARIABLES

    comfort = rms(bodyAcc);

    featureData = [featureData;features];

    roadLabels = [roadLabels;roadTypes(roadClass)];

    targetComfort = [targetComfort;comfort];

    if mod(k,50)==0
        fprintf('Generated %d / %d scenarios\n',k,N);
    end

end

%% CREATE DATASET TABLE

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

%% CREATE DATASET TABLE

X = array2table(featureData,...
    'VariableNames',featureNames);

% Assign road classification labels
X.Road_Class = categorical(roadLabels(:));

% Assign comfort prediction target
X.Comfort_RMS = targetComfort(:);

fprintf('\nDataset dimensions: %d rows x %d columns\n',...
    height(X),width(X));

%% SAVE DATASET

save(fullfile(dataFolder,...
    'TwinRideX_AI_Dataset.mat'),...
    'X','featureNames','roadTypes');

writetable(X,fullfile(dataFolder,...
    'TwinRideX_AI_Dataset.csv'));

fprintf('\n===== DATASET GENERATION COMPLETED =====\n');

fprintf('Total scenarios: %d\n',N);

fprintf('Features: %d\n',width(X)-2);

fprintf('Dataset saved successfully.\n');
