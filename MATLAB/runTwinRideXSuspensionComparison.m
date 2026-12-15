
function comparison = runTwinRideXSuspensionComparison(rootDir,roadType)

% TWINRIDE-X SUSPENSION COMPARISON
% Compares three damping configurations using the same
% quarter-car Simulink model and selected road profile.

fprintf('\n===== SUSPENSION COMPARISON =====\n');

matlabFolder = fullfile(rootDir,'MATLAB');
simFolder = fullfile(rootDir,'Simulink');

addpath(matlabFolder);
addpath(simFolder);

modelFile = fullfile(simFolder,'TwinRideX_QuarterCar.slx');

if ~isfile(modelFile)
    error('Quarter-car Simulink model not found.');
end

%% 1. PREPARE ROAD INPUT

[~,~,~,~,csNominal,~,Tsim] = prepare_simulink(roadType);

load_system(modelFile);

%% 2. DEFINE CONFIGURATIONS

dampingValues = [1000 1500 2500];

configurationNames = { ...
    'Soft Suspension', ...
    'Nominal Suspension', ...
    'Stiff Suspension'};

comparison.damping = dampingValues;
comparison.names = configurationNames;

comparison.bodyAcceleration = cell(1,3);
comparison.wheelAcceleration = cell(1,3);
comparison.suspensionResponse = cell(1,3);
comparison.RMS = zeros(3,3);

%% 3. RUN EACH CONFIGURATION

restoreDamping = onCleanup( ...
    @() assignin('base','cs',csNominal));

for i = 1:3

    fprintf('\nRunning %s: cs = %.0f Ns/m\n', ...
        configurationNames{i},dampingValues(i));

    % Change only suspension damping
    assignin('base','cs',dampingValues(i));

    simOut = sim('TwinRideX_QuarterCar', ...
        'StopTime',num2str(Tsim));

    % Extract model outputs
    simData = simOut.get('simulink_outputs');

    signalData = extractComparisonData(simData);

    % Try logged signals if fewer than three channels
    if size(signalData,2) < 3

        try
            logs = simOut.get('logsout');

            if isa(logs,'Simulink.SimulationData.Dataset')

                tempSignals = [];

                for j = 1:logs.numElements

                    element = logs.getElement(j);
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
            warning('Could not extract logged signals.');
        end

    end

    if size(signalData,2) < 3
        error('Three output channels are required for comparison.');
    end

    body = signalData(:,1);
    wheel = signalData(:,2);
    susp = signalData(:,3);

    valid = all(isfinite([body,wheel,susp]),2);

    body = body(valid);
    wheel = wheel(valid);
    susp = susp(valid);

    if numel(body) < 10
        error('Insufficient valid samples in configuration %d.',i);
    end

    comparison.bodyAcceleration{i} = body;
    comparison.wheelAcceleration{i} = wheel;
    comparison.suspensionResponse{i} = susp;

    fprintf('\n--- Signal diagnostics: %s ---\n',configurationNames{i});

    fprintf('Body: min=%g, max=%g, RMS=%.10g\n', ...
        min(body),max(body),sqrt(mean(body.^2)));

    fprintf('Wheel: min=%g, max=%g, RMS=%.10g\n', ...
        min(wheel),max(wheel),sqrt(mean(wheel.^2)));

    fprintf('Suspension: min=%g, max=%g, RMS=%.10g\n', ...
        min(susp),max(susp),sqrt(mean(susp.^2)));

    fprintf('Number of samples: %d\n',numel(body));

    comparison.RMS(i,:) = [ ...
        sqrt(mean(body.^2)), ...
        sqrt(mean(wheel.^2)), ...
        sqrt(mean(susp.^2))];

    fprintf('Body acceleration RMS: %.10g\n', ...
        comparison.RMS(i,1));

end

%% 4. IDENTIFY LOWEST BODY ACCELERATION RMS

[~,bestIndex] = min(comparison.RMS(:,1));

comparison.bestIndex = bestIndex;
comparison.bestConfiguration = configurationNames{bestIndex};

comparison.roadProfile = roadType;

%% 5. SAVE RESULTS

resultFolder = fullfile(rootDir,'Results');

if ~isfolder(resultFolder)
    mkdir(resultFolder);
end

save(fullfile(resultFolder, ...
    'TwinRideX_SuspensionComparison.mat'),'comparison');

fprintf('\nBest tested body-acceleration RMS: %s\n', ...
    comparison.bestConfiguration);

fprintf('Suspension comparison completed.\n');

end


%% LOCAL OUTPUT EXTRACTION FUNCTION

function data = extractComparisonData(x)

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
            error('Unsupported Simulink output structure.');
        end

    else

        error('Unsupported output class: %s',class(x));

    end

    if isvector(data)
        data = data(:);
    end

    if ndims(data)>2
        error('Unexpected output dimensions.');
    end

    data = double(data);

end
